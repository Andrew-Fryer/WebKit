// Copyright (C) 2020-2026 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_WEBCORE_SWIFT

private import Cxx
import Accelerate
public import AudioToolbox
import Darwin
import Synchronization
import WebCore_Private.Core.CARingBufferSwiftBridge
import os

// The audited `unsafe` of WebCore's CoreAudio glue: memory that C++ or CoreAudio hands over as pointers, and the atomics
// shared with other threads and processes. Apart from AudioUnitOwner.swift's AudioUnit calls, the rest of the glue is safe
// Swift over what this file lends it.
//
// Code that can run on an audio IO thread is written so that it needs no Swift runtime even at -Onone: no generics,
// closures, globals, classes or Optional payloads of classes; while loops; and memmove, memset and atomics only.

// MARK: The bounds of a ring

// The bounds of a ring are in a 32-byte, 8-byte-aligned header (CARingBufferBoundsStorage): a sequence count, then the
// bounds' startFrame, endFrame and writeAhead. All four words are only ever accessed atomically, because the writer can be
// another process. The writer makes the count odd, stores the bounds and makes the count even again; a reader keeps a copy
// of the bounds that it read between two loads of the same even count.
//
// This is the sequence lock of H.-J. Boehm, "Can Seqlocks Get Along with Programming Language Memory Models?" (HP
// Laboratories, HPL-2012-68, 2012), with its fences:
// - the reader loads the count with acquire ordering, the bounds relaxed, then has an acquire fence before it loads the
//   count again, relaxed. If the reader saw any store of a later write, the fence makes the second load see that write's
//   odd count, or a later count;
// - the writer stores the odd count relaxed and has a release fence before it stores the bounds relaxed, then stores the
//   even count with release ordering, so a reader that sees the even count sees the bounds.
//
// A writer in another process can keep the count odd, or change it all the time, so a reader gives up after
// ringBoundsLoadAttempts attempts and takes the last copy it read. Its callers clamp what they read to the ring.

private var ringHeaderByteCount: Int { 32 }

private var ringBoundsLoadAttempts: Int { 64 }

@inline(__always)
private func ringHeaderWord(_ header: UnsafeRawPointer, _ index: Int) -> UnsafePointer<Atomic<UInt64>> {
    // Safety: header is a live, 8-byte-aligned ring header of 32 bytes and index < 4, so the word is inside it.
    unsafe header.advanced(by: index &* 8).assumingMemoryBound(to: Atomic<UInt64>.self)
}

// The bounds a ring's writer stored, from a header at an address that C++ or the attachment of an audio unit vouches for.
func loadRingBounds(at header: UnsafeRawPointer) -> WebCore.CARingBufferBounds {
    var bounds = WebCore.CARingBufferBounds()
    var attempt = 0
    while attempt < ringBoundsLoadAttempts {
        // Safety: header is a live ring header, as the callers vouch; its words are accessed only atomically.
        let sequence = unsafe ringHeaderWord(header, 0).pointee.load(ordering: .acquiring)
        // Safety: see above.
        bounds.startFrame = unsafe ringHeaderWord(header, 1).pointee.load(ordering: .relaxed)
        // Safety: see above.
        bounds.endFrame = unsafe ringHeaderWord(header, 2).pointee.load(ordering: .relaxed)
        // Safety: see above.
        bounds.writeAhead = unsafe ringHeaderWord(header, 3).pointee.load(ordering: .relaxed)
        atomicMemoryFence(ordering: .acquiring)
        // Safety: see above.
        let sequenceAfter = unsafe ringHeaderWord(header, 0).pointee.load(ordering: .relaxed)
        if sequence == sequenceAfter && sequence & 1 == 0 {
            return bounds
        }
        attempt &+= 1
    }
    return bounds
}

private func storeRingBounds(at header: UnsafeMutableRawPointer, _ bounds: WebCore.CARingBufferBounds) {
    // Safety: header is a live ring header, passed only by callers that checked it with checkRingHeader.
    let sequence = unsafe ringHeaderWord(header, 0).pointee.load(ordering: .relaxed)
    // Safety: see above.
    unsafe ringHeaderWord(header, 0).pointee.store(sequence &+ 1, ordering: .relaxed)
    atomicMemoryFence(ordering: .releasing)
    // Safety: see above.
    unsafe ringHeaderWord(header, 1).pointee.store(bounds.startFrame, ordering: .relaxed)
    // Safety: see above.
    unsafe ringHeaderWord(header, 2).pointee.store(bounds.endFrame, ordering: .relaxed)
    // Safety: see above.
    unsafe ringHeaderWord(header, 3).pointee.store(bounds.writeAhead, ordering: .relaxed)
    // Safety: see above.
    unsafe ringHeaderWord(header, 0).pointee.store(sequence &+ 2, ordering: .releasing)
}

// Traps unless the header is whole and aligned for its atomics.
@inline(__always)
private func checkRingHeader(_ address: UnsafeRawPointer?, _ byteCount: Int) -> UnsafeRawPointer {
    precondition(byteCount >= ringHeaderByteCount)
    // Safety: only unwraps the optional address, which is checked and returned below.
    guard let address = unsafe address else {
        preconditionFailure()
    }
    precondition(Int(bitPattern: address) & 7 == 0)
    // Safety: only returns the address, checked above to be non-nil, 8-byte aligned and to cover the header.
    return unsafe address
}

// The bounds stored in the header of a ring that a C++ view lends.
func loadRingBounds(_ header: Span<UInt8>) -> WebCore.CARingBufferBounds {
    header.withUnsafeBytes { bytes in
        // Safety: checkRingHeader traps unless the bytes hold a whole, aligned header, which the span keeps live.
        unsafe loadRingBounds(at: checkRingHeader(bytes.baseAddress, bytes.count))
    }
}

// Stores bounds in the header of a ring that a C++ view lends.
func storeRingBounds(_ header: inout MutableSpan<UInt8>, _ bounds: WebCore.CARingBufferBounds) {
    header.withUnsafeMutableBytes { bytes in
        // Safety: checkRingHeader traps unless the bytes hold a whole, aligned header, which the span keeps live.
        let address = unsafe checkRingHeader(UnsafeRawPointer(bytes.baseAddress), bytes.count)
        // Safety: address is the checked header of the writable span, which the caller's ring view keeps live.
        unsafe storeRingBounds(at: UnsafeMutableRawPointer(mutating: address), bounds)
    }
}

// CARingBuffer::getFetchTimeBounds(), which may run on any thread, so it doesn't make a view.
@_expose(Cxx)
func caRingBufferFetchTimeBounds(
    _ geometry: WebCore.CARingBufferGeometry,
    _ header: UnsafePointer<WebCore.CARingBufferBoundsStorage>
) -> WebCore.CARingBufferBounds {
    // Safety: checkRingHeader traps unless header is non-nil, aligned, 32 bytes; CARingBuffer passes its m_timeBounds.
    let address = unsafe checkRingHeader(UnsafeRawPointer(header), ringHeaderByteCount)
    // Safety: address was checked above, and the C++ caller's ring stays live for the call.
    return caRingBufferFetchBounds(geometry, unsafe loadRingBounds(at: address))
}

// MARK: IO views

// What a render callback lends the code it calls for one quantum: the buffers of the AudioBufferList that CoreAudio passes
// it, a ring's channels and the unit's own samples. They can't outlive the callback, and every access is checked against
// the bytes they cover, as a span's is. They are not spans because a span's copy and fill need the Swift runtime at -Onone.

// Bytes that a render callback reads.
@safe struct IOConstBytes: ~Escapable {
    private let base: UnsafeRawPointer?
    let count: Int

    @_lifetime(borrow base)
    fileprivate init(_ base: UnsafeRawPointer?, _ count: Int) {
        precondition(count >= 0)
        // Safety: only compares base with nil.
        precondition(unsafe base != nil || count == 0)
        // Safety: base is non-nil unless count is 0 (checked above), and the view borrows it, so it is live.
        unsafe self.base = base
        self.count = count
    }

    fileprivate func address(_ offset: Int) -> UnsafeRawPointer {
        // Safety: only unwraps base, which traps when it is nil.
        guard let base = unsafe base else {
            preconditionFailure()
        }
        // Safety: callers check offset against count before calling, so the address is inside the bytes.
        return unsafe base.advanced(by: offset)
    }
}

// Bytes that a render callback writes.
@safe struct IOBytes: ~Copyable, ~Escapable {
    private let base: UnsafeMutableRawPointer?
    let count: Int

    @_lifetime(borrow base)
    fileprivate init(_ base: UnsafeMutableRawPointer?, _ count: Int) {
        precondition(count >= 0)
        // Safety: only compares base with nil.
        precondition(unsafe base != nil || count == 0)
        // Safety: base is non-nil unless count is 0 (checked above), and the view borrows it, so it is live.
        unsafe self.base = base
        self.count = count
    }

    private func address(_ offset: Int) -> UnsafeMutableRawPointer {
        // Safety: only unwraps base, which traps when it is nil.
        guard let base = unsafe base else {
            preconditionFailure()
        }
        // Safety: callers check offset against count before calling, so the address is inside the bytes.
        return unsafe base.advanced(by: offset)
    }

    // Zeroes byteCount bytes from offset, as memset does. Traps unless the range is inside the bytes.
    mutating func zero(at offset: Int, count byteCount: Int) {
        precondition(byteCount >= 0 && offset >= 0 && byteCount <= count &- offset)
        if byteCount == 0 {
            return
        }
        // Safety: offset and byteCount are inside the bytes (checked above), which are live and writable.
        _ = unsafe memset(address(offset), 0, byteCount)
    }

    // Copies byteCount bytes of source from sourceOffset to offset, as memmove does. Traps unless both ranges are inside
    // their bytes.
    mutating func copy(from source: borrowing IOConstBytes, at sourceOffset: Int, to offset: Int, count byteCount: Int) {
        precondition(
            byteCount >= 0 && sourceOffset >= 0 && offset >= 0 && byteCount <= source.count &- sourceOffset
                && byteCount <= count &- offset
        )
        if byteCount == 0 {
            return
        }
        // Safety: both ranges are inside their bytes (checked above), and memmove allows them to overlap.
        _ = unsafe memmove(address(offset), source.address(sourceOffset), byteCount)
    }

    // The 32-bit sample at index, as a float or as its bit pattern. Traps unless the sample is inside the bytes.
    func float(at index: Int) -> Float {
        precondition(index >= 0 && index < count / 4)
        // Safety: index < count / 4 (checked above), so the 4 bytes are inside the bytes; any bits are a valid Float.
        return unsafe address(0).loadUnaligned(fromByteOffset: index &* 4, as: Float.self)
    }

    func sampleBits(at index: Int) -> UInt32 {
        precondition(index >= 0 && index < count / 4)
        // Safety: index < count / 4 (checked above), so the 4 bytes are inside the bytes; any bits are a valid UInt32.
        return unsafe address(0).loadUnaligned(fromByteOffset: index &* 4, as: UInt32.self)
    }

    mutating func setFloat(_ value: Float, at index: Int) {
        precondition(index >= 0 && index < count / 4)
        // Safety: index < count / 4 (checked above), so the 4 bytes are inside the writable bytes.
        unsafe address(0).storeBytes(of: value, toByteOffset: index &* 4, as: Float.self)
    }

    mutating func setSampleBits(_ value: UInt32, at index: Int) {
        precondition(index >= 0 && index < count / 4)
        // Safety: see above.
        unsafe address(0).storeBytes(of: value, toByteOffset: index &* 4, as: UInt32.self)
    }
}

// The AudioBufferList that CoreAudio passes a render callback. Its buffer count and sizes are read when they are used, and
// trusted, as the C++ that reads an AudioBufferList does.
@safe struct IOBufferList: ~Copyable, ~Escapable {
    private let list: UnsafeMutablePointer<AudioBufferList>

    @_lifetime(borrow list)
    fileprivate init(_ list: UnsafeMutablePointer<AudioBufferList>) {
        // Safety: list is the AudioBufferList that CoreAudio passes the callback, live for it; the view borrows list.
        unsafe self.list = list
    }

    var bufferCount: Int {
        // Safety: reads mNumberBuffers of the live list.
        Int(unsafe list.pointee.mNumberBuffers)
    }

    private func buffer(_ index: Int) -> UnsafeMutablePointer<AudioBuffer> {
        precondition(index >= 0 && index < bufferCount)
        // mBuffers follows mNumberBuffers, aligned for AudioBuffer's pointer.
        let first = unsafe UnsafeMutableRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
        // Safety: index < bufferCount (checked above), and CoreAudio lays out that many AudioBuffers after the count.
        return unsafe first.advanced(by: index)
    }

    @_lifetime(&self)
    mutating func bytes(_ index: Int) -> IOBytes {
        // Safety: buffer(index) checks index < bufferCount.
        let buffer = unsafe buffer(index)
        // Safety: the list gives mData mDataByteSize bytes, live for the callback; the init rejects nil with a count.
        let bytes = unsafe IOBytes(buffer.pointee.mData, Int(buffer.pointee.mDataByteSize))
        // Safety: the bytes borrow the list through self, so they cannot outlive it.
        return unsafe _overrideLifetime(bytes, mutating: &self)
    }

    mutating func setDataByteSize(_ index: Int, _ size: UInt32) {
        // Safety: index < bufferCount (checked by buffer()), and the list is live and writable.
        unsafe buffer(index).pointee.mDataByteSize = size
    }
}

// The buffers of an AudioBufferList that a store reads, as the list lays them out. Their count, sizes and pointers are
// trusted, as the C++ that reads an AudioBufferList trusts them.
@safe struct IOSourceBuffers: ~Escapable {
    private let buffers: UnsafePointer<AudioBuffer>?
    let count: Int

    @_lifetime(borrow buffers)
    fileprivate init(_ buffers: UnsafePointer<AudioBuffer>?, _ count: Int) {
        precondition(count >= 0)
        // Safety: only compares buffers with nil.
        precondition(unsafe buffers != nil || count == 0)
        // Safety: buffers is non-nil unless count is 0 (checked above), and the view borrows it, so it is live.
        unsafe self.buffers = buffers
        self.count = count
    }

    @_lifetime(copy self)
    func bytes(_ index: Int) -> IOConstBytes {
        precondition(index >= 0 && index < count)
        // Safety: only unwraps buffers, which traps when it is nil.
        guard let buffers = unsafe buffers else {
            preconditionFailure()
        }
        // Safety: index < count (checked above), so the AudioBuffer is inside the list.
        let buffer = unsafe buffers.advanced(by: index).pointee
        // Safety: the buffer gives mData mDataByteSize bytes, live as long as the list; nil with a count traps.
        let bytes = unsafe IOConstBytes(UnsafeRawPointer(buffer.mData), Int(buffer.mDataByteSize))
        // Safety: the bytes copy self's lifetime, so they cannot outlive the list.
        return unsafe _overrideLifetime(bytes, copying: self)
    }
}

// The header of a ring that a store writes, whose bounds it stores as the seqlock's writer.
@safe struct IORingHeader: ~Copyable, ~Escapable {
    private let address: UnsafeMutableRawPointer

    @_lifetime(borrow address)
    fileprivate init(_ address: UnsafeMutableRawPointer) {
        // Safety: address is the ring header lent by the store, live for this view, which borrows it.
        unsafe self.address = address
    }

    mutating func store(_ bounds: WebCore.CARingBufferBounds) {
        // Safety: address is a live, aligned ring header, as the view's creator checked.
        unsafe storeRingBounds(at: address, bounds)
    }
}

// The bytes a span lends, as an IO view, for the C++ entries that take views and share the IO path's kernels.
@_lifetime(copy span)
private func ioConstBytes(_ span: Span<UInt8>) -> IOConstBytes {
    let base = span.withUnsafeBytes { $0.baseAddress }
    // Safety: base and count come from the same span, which stays borrowed for the bytes' lifetime.
    let bytes = unsafe IOConstBytes(base, span.count)
    // Safety: the bytes copy the span's lifetime, so they cannot outlive it.
    return unsafe _overrideLifetime(bytes, copying: span)
}

@_lifetime(&span)
private func ioBytes(_ span: inout MutableSpan<UInt8>) -> IOBytes {
    let count = span.count
    let base = span.withUnsafeMutableBytes { $0.baseAddress }
    // Safety: base and count come from the same span, which stays borrowed for the bytes' lifetime.
    let bytes = unsafe IOBytes(base, count)
    // Safety: the bytes borrow the span, so they cannot outlive it.
    return unsafe _overrideLifetime(bytes, mutating: &span)
}

// CARingBuffer::store() (CARingBuffer.swift's caRingBufferStore()), through the store core the IO path shares. False for
// CARingBuffer::TooMuch.
func storeThroughIOViews(
    _ ring: inout WebCore.CARingBufferWriteView,
    _ storeBounds: inout WebCore.CARingBufferBounds,
    _ source: borrowing WebCore.ConstAudioBufferListView,
    _ frameCount: UInt64,
    _ startFrame: UInt64,
    _ writeAhead: UInt64
) -> Bool {
    guard let plan = planRingStore(ring.geometry(), storeBounds, frameCount, startFrame, writeAhead) else {
        return frameCount == 0
    }
    let bufferCount = source.bufferCount()
    assert(bufferCount == plan.layout.channelCount)
    if plan.publishesBoundsBefore {
        var header: MutableSpan<UInt8> = ring.mutableHeader()
        storeRingBounds(&header, plan.boundsBefore)
        storeBounds = plan.boundsBefore
    }
    do {
        var channelSpan: MutableSpan<UInt8> = ring.mutableChannels()
        var channels = ioBytes(&channelSpan)
        var channel: UInt32 = 0
        while channel < plan.layout.channelCount {
            if channel < bufferCount {
                let bytes: Span<UInt8> = source.bytes(channel)
                storeRingChannel(plan, &channels, channel, ioConstBytes(bytes))
            } else {
                zeroRingChannel(plan, &channels, channel)
            }
            channel &+= 1
        }
    }
    var header: MutableSpan<UInt8> = ring.mutableHeader()
    storeRingBounds(&header, plan.boundsAfter)
    storeBounds = plan.boundsAfter
    return true
}

// MARK: Render state

// What an output unit's render callback keeps between quanta, at an address that stays put from before the callback is
// installed until after the unit is disposed of (AudioUnitOwner). The main thread changes it only while the unit is
// stopped.
@unsafe struct OutputRenderState: ~Copyable {
    let isRendering = Atomic<Bool>(false)
    // AudioUnitEvent bits for the main thread, which the IO thread wakes through controlSemaphore.
    let pendingEvents = Atomic<UInt32>(0)
    var controlSemaphore: semaphore_t = 0
    // Safety: only builds the C++ attachment, whose pointers are all null until a ring is attached.
    var ring = unsafe WebCore.AudioOutputUnitRingAttachment()
    var startFrame: UInt64 = 0
    let lastRenderedSamples: UnsafeMutableRawPointer
    let lastRenderedSampleCount: Int
    // A track renderer's: the sample time of the last quantum (0 before the first), how to clip its output, and what it
    // renders from, a GPU-process track playout or the C++ render callback of an in-process track renderer.
    var lastSampleTime: UInt64 = 0
    var clipFormat: UInt8 = 0
    var track: UnsafeMutablePointer<TrackPlayoutState>? = nil
    var cxxRender: AURenderCallback? = nil
    var cxxRefCon: UnsafeMutableRawPointer? = nil
    // A capture unit's (AudioCaptureUnit.swift): what renders its microphone, AudioUnitRender() on its AudioUnit or the
    // mock's render function, into its own buffers; how it times a quantum; whom it delivers the quantum to; the main
    // thread's switches; the speaker's snapshot hand-off (CaptureSnapshot); and its counters.
    var captureRender: CaptureRenderFunction? = nil
    var captureRenderTarget: UnsafeMutableRawPointer? = nil
    var microphoneList: UnsafeMutablePointer<AudioBufferList>? = nil
    var microphoneData: UnsafeMutableRawPointer? = nil
    var microphoneBufferByteCount: Int = 0
    var microphoneChannelsPerBuffer: UInt32 = 0
    var microphoneSampleRate: Float64 = 0
    var dtsConversionRatio: Float64 = 0
    var speakerBytesPerFrame: UInt64 = 0
    var cxxDeliveryContext: UnsafeMutableRawPointer? = nil
    let isCapturing = Atomic<Bool>(false)
    let isProducingMicrophoneSamples = Atomic<Bool>(false)
    let isReconfiguring = Atomic<Bool>(false)
    let speakerStartPending = Atomic<Bool>(false)
    let speakerStartAcknowledged = Atomic<Bool>(false)
    let microphoneProcCount = Atomic<UInt64>(0)
    // 0, or failedRenderFlag and the frame count of the first quantum the microphone buffer was too small for.
    let failedRenderFrames = Atomic<UInt64>(0)
    // The microphone's format, as AudioStreamPCMFormat for the volume, and whole for the sinks.
    var microphonePCMFormat: UInt32 = 0
    var microphoneFormat = AudioStreamBasicDescription()
    // Set by the main thread: the next microphone quantum is an event (AudioUnitEvent.firstMicrophoneQuantum).
    let isFirstMicrophoneQuantumArmed = Atomic<Bool>(false)
    // Safety: only builds a mailbox whose pointers are all nil.
    var speakerMailbox = unsafe SnapshotMailbox()
    // Safety: see above.
    var microphoneMailbox = unsafe SnapshotMailbox()
}

// The hand-off of what an IO callback renders with: the main thread publishes immutable snapshots, the IO thread takes the
// latest at its next quantum without waiting, and the main thread frees the one it retires, at the next publication or
// once the unit stops.
@unsafe struct SnapshotMailbox: ~Copyable {
    // Safety: the atomic starts nil; snapshots are published and freed by the owners the comment above names.
    let pending = unsafe Atomic<UnsafeMutableRawPointer?>(nil)
    // Safety: see above.
    let retired = unsafe Atomic<UnsafeMutableRawPointer?>(nil)
    // The IO thread's, or the main thread's while the unit is stopped.
    var current: UnsafeMutableRawPointer? = nil
}

// AudioUnitRender()'s signature, which the mock capture unit's render function shares.
typealias CaptureRenderFunction = @convention(c) (
    UnsafeMutableRawPointer, UnsafeMutablePointer<UInt32>?, UnsafePointer<AudioTimeStamp>, UInt32, UInt32,
    UnsafeMutablePointer<AudioBufferList>
) -> OSStatus

// The events of a unit's IO thread that only the main thread can act on (WebCore::AudioOutputUnit::Event).
enum AudioUnitEvent {
    // A track renderer saw its timeline jump.
    static var timelineDiscontinuity: UInt32 { 1 }
    // A capture unit's speaker callback ran for the first time since the unit started.
    static var speakerStarting: UInt32 { 2 }
    // A capture unit's microphone buffer was too small for a quantum (failedRenderFrames).
    static var microphoneBufferTooSmall: UInt32 { 4 }
    // A capture unit's microphone produced a quantum since the main thread armed it.
    static var firstMicrophoneQuantum: UInt32 { 8 }
    // A capture unit's producer sink stored its first quantum.
    static var sinkStarted: UInt32 { 16 }
}

// How a track renderer clips its output (CAAudioStreamDescription::PCMFormat): Float32 and Float64 to [-1, 1].
enum TrackClipFormat {
    static var none: UInt8 { 0 }
    static var float32: UInt8 { 1 }
    static var float64: UInt8 { 2 }
}

// An output unit's render state, which its owner frees. The IO threads and the mock capture unit's queue use it too.
@safe struct RenderStateReference: @unchecked Sendable {
    fileprivate let state: UnsafeMutablePointer<OutputRenderState>

    var refCon: UnsafeMutableRawPointer {
        // Safety: only exposes the state's address as the refCon, which stays valid until freeRenderState().
        unsafe UnsafeMutableRawPointer(state)
    }
}

// The state of a render callback that remembers sampleCapacity samples between quanta, zeroed.
func makeRenderState(sampleCapacity: Int) -> RenderStateReference {
    precondition(sampleCapacity >= 0 && sampleCapacity <= Int.max / 4)
    let samples = UnsafeMutableRawPointer.allocate(byteCount: sampleCapacity &* 4, alignment: 16)
    // Safety: samples was allocated above with sampleCapacity * 4 bytes.
    unsafe samples.initializeMemory(as: UInt8.self, repeating: 0, count: sampleCapacity &* 4)
    let state = UnsafeMutablePointer<OutputRenderState>.allocate(capacity: 1)
    // Safety: state was allocated above for one OutputRenderState and is uninitialized, so this is its first write.
    unsafe state.initialize(to: OutputRenderState(lastRenderedSamples: samples, lastRenderedSampleCount: sampleCapacity))
    // Safety: state was initialized above, and no render callback has the state yet.
    unsafe state.pointee.controlSemaphore = audioControlSemaphore()
    // Safety: the reference keeps the state allocated above, which freeRenderState() frees once.
    return unsafe RenderStateReference(state: state)
}

// The main thread's, while the unit is stopped.
func setTrackClipFormat(_ reference: RenderStateReference, _ format: UInt8) {
    // Safety: the reference's state is live until freeRenderState(), and the unit is stopped, as above.
    unsafe reference.state.pointee.clipFormat = format
}

// Main thread only: the events that the unit's IO thread posted since the last call.
func takeRenderStateEvents(_ reference: RenderStateReference) -> UInt32 {
    // Safety: the reference's state is live until freeRenderState(), and this only exchanges an atomic.
    unsafe reference.state.pointee.pendingEvents.exchange(0, ordering: .acquiring)
}

// MARK: The control thread

// IO threads can't dispatch to the main thread, so a unit's posts an event bit and signals this process's audio control
// semaphore, which wakes a thread that has C++ hop to the main thread (audioUnitEventsArrived()).

private let controlSemaphore = Mutex<semaphore_t>(0)

// Main thread only: the semaphore, which starts the control thread the first time.
private func audioControlSemaphore() -> semaphore_t {
    precondition(WTF.isMainThread())
    let (semaphore, isNew) = controlSemaphore.withLock { stored -> (semaphore_t, Bool) in
        if stored != 0 {
            return (stored, false)
        }
        var semaphore: semaphore_t = 0
        // Safety: semaphore is a live local that the call writes.
        precondition(unsafe semaphore_create(mach_task_self_, &semaphore, SYNC_POLICY_FIFO, 0) == KERN_SUCCESS)
        stored = semaphore
        return (semaphore, true)
    }
    if isNew {
        startAudioControlThread(semaphore)
    }
    return semaphore
}

// On an IO thread: wait-free.
@inline(__always)
private func postEvent(_ state: UnsafeMutablePointer<OutputRenderState>, _ event: UInt32) {
    // Safety: state is live until freeRenderState(), which runs after the unit is disposed, so after this IO thread.
    _ = unsafe state.pointee.pendingEvents.bitwiseOr(event, ordering: .releasing)
    // Safety: see above; the semaphore was set at makeRenderState and signalling it touches no memory of ours.
    _ = unsafe semaphore_signal(state.pointee.controlSemaphore)
}

// Only once the unit that renders with it is disposed of.
func freeRenderState(_ reference: RenderStateReference) {
    // Safety: the reference's state is the allocation makeRenderState made, freed here once after the unit is disposed.
    let samples = unsafe reference.state.pointee.lastRenderedSamples
    // Safety: see above.
    unsafe reference.state.deinitialize(count: 1)
    // Safety: see above.
    unsafe reference.state.deallocate()
    // Safety: samples is the allocation makeRenderState made, freed here once.
    unsafe samples.deallocate()
}

// MARK: The output units

// AudioOutputUnit.swift's units by identifier, on WebCore's main thread only (which is the web thread on iOS's WebKit1, so
// not the main actor).
nonisolated(unsafe) private var outputUnits: [UInt64: OutputUnit] = [:]

private let lastOutputUnitIdentifier = Atomic<UInt64>(0)

// An identifier for an output or capture unit, a sink, a track playout or a capture controller, which share them.
func nextAudioUnitIdentifier() -> UInt64 {
    precondition(WTF.isMainThread())
    return lastOutputUnitIdentifier.wrappingAdd(1, ordering: .relaxed).newValue
}

func addOutputUnit(_ unit: OutputUnit) -> UInt64 {
    precondition(WTF.isMainThread())
    let identifier = lastOutputUnitIdentifier.wrappingAdd(1, ordering: .relaxed).newValue
    // Safety: main thread only, checked above.
    unsafe outputUnits[identifier] = unit
    return identifier
}

func outputUnit(_ identifier: UInt64) -> OutputUnit? {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    return unsafe outputUnits[identifier]
}

func removeOutputUnit(_ identifier: UInt64) -> OutputUnit? {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    return unsafe outputUnits.removeValue(forKey: identifier)
}

extension SwiftRenderCallback {
    var function: AURenderCallback {
        switch self {
        case .remoteDestination:
            // Safety: only names a @convention(c) render callback that this module defines.
            unsafe remoteDestinationRenderCallback
        case .trackPlayout:
            // Safety: see above.
            unsafe trackRendererRenderCallback
        case .inProcessTrack:
            // Safety: see above.
            unsafe inProcessTrackRendererRenderCallback
        case .microphone:
            // Safety: see above.
            unsafe microphoneRenderCallback
        case .speaker:
            // Safety: see above.
            unsafe speakerRenderCallback
        }
    }
}

// What AudioOutputUnit.swift's units take from C++ as pointers.
extension OutputUnit {
    func setObject(_ object: UnsafeMutableRawPointer?, for property: AudioUnitPropertyID) -> OSStatus {
        if let owner = stopped.take() {
            // Safety: object is the C++ caller's live object (or nil) for the property, taken as the AudioUnit's data.
            let status = unsafe owner.setObject(object, for: property)
            stopped = consume owner
            return status
        }
        if let unit = running.take() {
            // Safety: see above.
            let status = unsafe unit.setObject(object, for: property)
            running = consume unit
            return status
        }
        return kAudio_ParamError
    }

    func setCxxRenderCallback(_ callback: AURenderCallback, _ refCon: UnsafeMutableRawPointer?) {
        precondition(!isRunning)
        if kind == .trackRenderer {
            precondition(!rendersPlayout)
            if let renderState {
                // Safety: the unit is stopped, so no IO thread reads the state, which stays live until freed.
                unsafe setTrackRenderSource(renderState, nil, callback, refCon)
                // Safety: only compares refCon with nil.
                hasRenderCallback = unsafe refCon != nil
            }
            return
        }
        precondition(kind == .inProcessDestination)
        hasRenderCallback = true
        if let owner = stopped.take() {
            // Safety: callback and refCon are the C++ unit's, which disposes this unit after callbacks.
            _ = unsafe owner.setRenderCallback(callback, refCon, scope: renderCallbackScope)
            stopped = consume owner
        }
    }

    func attachTrackPlayout(_ track: TrackPlayout) {
        precondition(kind == .trackRenderer && rendersPlayout && !isRunning)
        if let renderState {
            setTrackRenderSource(renderState, track, nil, nil)
            trackPlayout = track
            hasRenderCallback = true
        }
    }

    func renderForTesting(
        _ ioData: UnsafeMutablePointer<AudioBufferList>,
        _ frameCount: UInt32,
        _ sampleTime: Float64,
        _ throughAudioUnit: Bool,
        _ actionFlags: UnsafeMutablePointer<UInt32>
    ) -> OSStatus {
        precondition(kind != .inProcessDestination && hasRenderCallback && (kind == .genericOutputForTesting || !throughAudioUnit))
        guard let renderCallback, let owner = stopped.take() else {
            return kAudio_ParamError
        }
        // Safety: ioData and actionFlags are the caller's live buffers for this call; the stopped unit renders here.
        let status = unsafe owner.renderForTesting(renderCallback, ioData, frameCount, sampleTime, throughAudioUnit, actionFlags)
        stopped = consume owner
        return status
    }
}

// Sets a global property whose value is an object, such as kAudioOutputUnitProperty_IntendedSpatialExperience.
@_expose(Cxx)
func audioOutputUnitSetObjectProperty(_ identifier: UInt64, _ property: UInt32, _ object: UnsafeMutableRawPointer?) -> Int32 {
    guard let unit = outputUnit(identifier) else {
        return kAudio_ParamError
    }
    // Safety: object is the C++ caller's live object (or nil) for the property, as setObject requires.
    return unsafe unit.setObject(object, for: property)
}

// MARK: Track playouts

// What a GPU-process track renderer and the capture unit's speaker callback play out
// (RemoteAudioMediaStreamTrackRendererInternalUnitManagerUnit): the ring the web process writes, the semaphore it signals for
// each chunk of frameChunkSize frames it asks for, and where it reads. The main thread changes it only while it holds
// isRendering; a render callback that finds it held outputs silence.
@unsafe struct TrackPlayoutState: ~Copyable {
    let isRendering = Atomic<Bool>(false)
    // Safety: only builds the C++ attachment, whose pointers are all null until a ring is attached.
    var ring = unsafe WebCore.AudioOutputUnitRingAttachment()
    var readOffset: UInt64 = 0
    var generateOffset: UInt64 = 0
    var frameChunkSize: UInt64 = 0
    var bytesPerFrame: UInt64 = 0
}

// A track playout on the main thread. Its state lives until the last of its owners (the GPU process's track renderer
// unit, or the table until audioTrackPlayoutDestroy()), the track renderer units that render from it and the capture
// snapshots that hold it lets go.
@_spi(WebKitGPU)
@safe public final class TrackPlayout {
    fileprivate let state: UnsafeMutablePointer<TrackPlayoutState>
    // What keeps the ring and the semaphore that attach() attached alive, until another attach().
    private var ringOwner: SharedAudioRing?
    private var semaphoreOwner: AudioSemaphoreRight?

    public init() {
        // Safety: allocates room for one TrackPlayoutState, initialized next and freed once in deinit.
        unsafe state = UnsafeMutablePointer<TrackPlayoutState>.allocate(capacity: 1)
        // Safety: state was allocated above for one TrackPlayoutState and is uninitialized, so this is its first write.
        unsafe state.initialize(to: TrackPlayoutState())
    }

    // The ring the web process writes (or none), read from its start in chunks of frameChunkSize frames of bytesPerFrame
    // bytes, and the semaphore signalled for each chunk (or none). Once this returns, no render callback reads the previous
    // ring or signals the previous semaphore.
    public func attach(ring: SharedAudioRing?, semaphore: AudioSemaphoreRight?, frameChunkSize: UInt64, bytesPerFrame: UInt64) {
        // Safety: the attachment points into the ring's memory, which this function holds, then ringOwner keeps.
        var attachment = unsafe ring?.attachment ?? WebCore.AudioOutputUnitRingAttachment()
        let port = semaphore?.port ?? 0
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.semaphore = port
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.frameChunkSize = frameChunkSize
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.bytesPerFrame = bytesPerFrame
        // Safety: only reads the local attachment, and traps unless its header, channels and counter fit.
        unsafe checkRingAttachment(attachment)
        // Safety: attachRing waits for render callbacks to finish, then stores the attachment, kept by ringOwner.
        unsafe attachRing(attachment)
        ringOwner = ring
        semaphoreOwner = semaphore
    }

    deinit {
        // Safety: state is the allocation made in init, freed here once when the last owner lets go.
        unsafe state.deinitialize(count: 1)
        // Safety: see above.
        unsafe state.deallocate()
    }

    // A new ring, read from its start in chunks of the attachment's frameChunkSize frames of bytesPerFrame bytes. Waits for
    // a render callback that is rendering from the track to finish, as the C++ waited for the speaker callback's lock.
    func attachRing(_ attachment: WebCore.AudioOutputUnitRingAttachment) {
        precondition(WTF.isMainThread())
        // Safety: state is live until deinit, and isRendering is an atomic.
        while unsafe state.pointee.isRendering.exchange(true, ordering: .acquiring) {
            sched_yield()
        }
        // Safety: this thread holds isRendering, so no render callback reads these fields.
        unsafe state.pointee.ring = attachment
        // Safety: see above.
        unsafe state.pointee.ring.frameCounter = nil
        // Safety: see above.
        unsafe state.pointee.readOffset = 0
        // Safety: see above.
        unsafe state.pointee.generateOffset = 0
        // Safety: see above.
        unsafe state.pointee.frameChunkSize = attachment.frameChunkSize
        // Safety: see above.
        unsafe state.pointee.bytesPerFrame = attachment.bytesPerFrame
        // Safety: only releases isRendering, which this thread holds.
        unsafe state.pointee.isRendering.store(false, ordering: .releasing)
    }
}

// Safety: only the main thread accesses it, which trackPlayout() and the create and destroy functions check.
nonisolated(unsafe) private var trackPlayouts: [UInt64: TrackPlayout] = [:]

// MARK: Rings and semaphores that Swift owns

// A send right of this process's own to a semaphore that another process waits on, which a unit's IO thread signals for as
// long as the unit holds this.
@_spi(WebKitGPU)
public final class AudioSemaphoreRight: Sendable {
    let port: mach_port_t

    // A right of its own to the semaphore that port names, to which the caller holds a send right. nil if it holds none.
    public init?(port: mach_port_t) {
        // Safety: mach_task_self_ is set before any Swift code runs, and never changes.
        guard port != mach_port_t(MACH_PORT_NULL), unsafe mach_port_mod_refs(mach_task_self_, port, MACH_PORT_RIGHT_SEND, 1) == KERN_SUCCESS
        else {
            return nil
        }
        self.port = port
    }

    deinit {
        // Safety: as in init. The right is this object's own, which only this deinit gives up.
        _ = unsafe mach_port_deallocate(mach_task_self_, port)
    }
}

// A ring that the web process writes and units' IO threads read, in memory mapped read-only (ConsumerSharedCARingBuffer):
// its bounds' 32 bytes, then its channels. The IO threads read it through the attachment of a unit that holds this.
@_spi(WebKitGPU)
public final class SharedAudioRing: Sendable {
    private let memory: SharedMemoryMapping
    private let bytesPerFrame: UInt64
    private let capacityBytes: UInt64
    private let channelCount: UInt32
    private let frameCount: UInt32

    // ConsumerSharedCARingBuffer::map(): nil unless the memory holds a ring of at least frameCount frames of
    // channelStreamCount channels of bytesPerFrame bytes, as the values of a handle from another process must be checked.
    public init?(memory: SharedMemoryMapping, bytesPerFrame: UInt32, channelStreamCount: UInt32, frameCount: UInt64) {
        let storage = caRingBufferMappedStorageSize(bytesPerFrame, frameCount, channelStreamCount, UInt64(ringHeaderByteCount))
        guard storage.isValid else {
            sharedRingLogger.fault("ConsumerSharedCARingBuffer::map: Invalid frame count, or overflowed when trying to compute the storage size")
            return nil
        }
        guard memory.size >= storage.byteCount, storage.byteCount <= UInt64(Int.max) else {
            sharedRingLogger.fault("ConsumerSharedCARingBuffer::map: Storage size is insufficient for format and frameCount")
            return nil
        }
        // The bounds are accessed atomically, 8 bytes at a time.
        guard memory.address & 7 == 0 else {
            sharedRingLogger.fault("ConsumerSharedCARingBuffer::map: The storage is misaligned")
            return nil
        }
        let geometry = caRingBufferMakeGeometry(UInt64(bytesPerFrame), storage.frameCount, channelStreamCount)
        self.memory = memory
        self.bytesPerFrame = geometry.bytesPerFrame
        capacityBytes = geometry.capacityBytes
        channelCount = geometry.channelCount
        self.frameCount = geometry.frameCount
    }

    // The ring of a stream of the given format: its frames' bytes, and one channel, or one per channel if not interleaved.
    public convenience init?(memory: SharedMemoryMapping, format: AudioStreamBasicDescription, frameCount: UInt64) {
        let channelStreamCount = format.mFormatFlags & kAudioFormatFlagIsNonInterleaved != 0 ? format.mChannelsPerFrame : 1
        self.init(memory: memory, bytesPerFrame: format.mBytesPerFrame, channelStreamCount: channelStreamCount, frameCount: frameCount)
    }

    // The ring, for a unit that holds this for as long as its IO thread may read it. init checked that the mapping covers
    // the header and the channels.
    fileprivate var attachment: WebCore.AudioOutputUnitRingAttachment {
        var geometry = WebCore.CARingBufferGeometry()
        geometry.bytesPerFrame = bytesPerFrame
        geometry.capacityBytes = capacityBytes
        geometry.channelCount = channelCount
        geometry.frameCount = frameCount
        // Safety: only builds the attachment, whose pointers are null until set below.
        var attachment = unsafe WebCore.AudioOutputUnitRingAttachment()
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.geometry = geometry
        // Safety: the mapping's address isn't 0 (SharedMemoryMapping), and the header and the channels are inside it.
        let base = unsafe UnsafeRawPointer(bitPattern: UInt(memory.address))
        // Safety: base is the mapping's non-zero address and the header is inside it, as the comment above says.
        unsafe attachment.header = base.map { unsafe $0.assumingMemoryBound(to: WebCore.CARingBufferBoundsStorage.self) }
        // Safety: the channels start after the header, inside the mapping, as the comment above says.
        unsafe attachment.channels = base.map { unsafe $0.advanced(by: ringHeaderByteCount).assumingMemoryBound(to: UInt8.self) }
        let channelsByteCount = capacityBytes &* UInt64(channelCount)
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.channelsByteCount = channelsByteCount
        // Safety: returns the attachment, whose pointers stay valid while its owner keeps the ring, as above.
        return unsafe attachment
    }
}

private let sharedRingLogger = Logger(subsystem: "com.apple.WebKit", category: "Media")

// A ring that a microphone's producer sink writes for another process, which maps it read-only through a memory entry of
// its memory (ProducerSharedCARingBuffer): zero-filled memory of its bounds' 32 bytes, then its channels, which this owns.
@_spi(WebKitGPU)
public final class SharedAudioProducerRing: Sendable {
    private let address: mach_vm_address_t
    private let byteCount: UInt64
    // The frames it holds: the requested count, rounded up to a power of two.
    public let frameCount: UInt64
    private let bytesPerFrame: UInt64
    private let capacityBytes: UInt64
    private let channelCount: UInt32
    private let geometryFrameCount: UInt32

    // ProducerSharedCARingBuffer::allocate(): nil if the storage size overflows or the memory can't be allocated.
    public init?(format: AudioStreamBasicDescription, frameCount: UInt64) {
        let channelStreamCount = format.mFormatFlags & kAudioFormatFlagIsNonInterleaved != 0 ? format.mChannelsPerFrame : 1
        let storage = caRingBufferStorageSize(format.mBytesPerFrame, frameCount, channelStreamCount, UInt64(ringHeaderByteCount))
        guard storage.isValid else {
            sharedRingLogger.fault("ProducerSharedCARingBuffer::allocate: Overflowed when trying to compute the storage size")
            return nil
        }
        var allocatedAddress: mach_vm_address_t = 0
        // Safety: mach_task_self_ is set before any Swift code runs, and never changes. mach_vm_allocate() only writes the
        // address, before it returns. The memory is zero-filled, so its bounds are those of an empty ring.
        let result = unsafe mach_vm_allocate(mach_task_self_, &allocatedAddress, storage.byteCount, VM_FLAGS_ANYWHERE | VM_FLAGS_PURGABLE)
        guard result == KERN_SUCCESS, allocatedAddress != 0 else {
            sharedRingLogger.error("SharedMemory::allocate: Failed to allocate mach_vm_allocate shared memory (\(storage.byteCount) bytes). (\(result))")
            return nil
        }
        let geometry = caRingBufferMakeGeometry(UInt64(format.mBytesPerFrame), storage.frameCount, channelStreamCount)
        address = allocatedAddress
        byteCount = storage.byteCount
        self.frameCount = storage.frameCount
        bytesPerFrame = geometry.bytesPerFrame
        capacityBytes = geometry.capacityBytes
        channelCount = geometry.channelCount
        geometryFrameCount = geometry.frameCount
    }

    deinit {
        // Safety: as in init. The memory is this object's own, which only this deinit gives up.
        let result = unsafe mach_vm_deallocate(mach_task_self_, address, byteCount)
        if result != KERN_SUCCESS {
            sharedRingLogger.error("SharedMemory::~SharedMemory: Failed to deallocate shared memory. (\(result))")
        }
    }

    // The size of the ring's memory, and a send right, which the caller owns, to a read-only memory entry of it for another
    // process to map, as SharedMemory::createHandle(Protection::ReadOnly) makes; nil if it can't be made.
    public func makeReadOnlyMemoryEntry() -> (port: mach_port_t, size: UInt64)? {
        var memoryObjectSize = memory_object_size_t(byteCount)
        var port = mach_port_t(MACH_PORT_NULL)
        let protection = VM_PROT_READ | VM_PROT_IS_MASK | MAP_MEM_VM_SHARE | MAP_MEM_USE_DATA_ADDR
        // Safety: as in init. mach_make_memory_entry_64() only writes the size and the port, before it returns, and the
        // entry covers this object's own memory.
        let result = unsafe mach_make_memory_entry_64(mach_task_self_, &memoryObjectSize, memory_object_offset_t(address), protection, &port, mach_port_t(MACH_PORT_NULL))
        guard result == KERN_SUCCESS else {
            sharedRingLogger.error("SharedMemory::makeMemoryEntry: Failed to create a mach port for shared memory. (\(result))")
            return nil
        }
        precondition(memoryObjectSize >= byteCount)
        return (port, byteCount)
    }

    // The ring, for a producer sink that holds this for as long as its IO thread may write it.
    fileprivate var attachment: WebCore.AudioOutputUnitRingAttachment {
        var geometry = WebCore.CARingBufferGeometry()
        geometry.bytesPerFrame = bytesPerFrame
        geometry.capacityBytes = capacityBytes
        geometry.channelCount = channelCount
        geometry.frameCount = geometryFrameCount
        // Safety: only builds the attachment, whose pointers are null until set below.
        var attachment = unsafe WebCore.AudioOutputUnitRingAttachment()
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.geometry = geometry
        // Safety: the address isn't 0 (init), and the memory holds the header and then the channels (caRingBufferStorageSize()).
        let base = unsafe UnsafeRawPointer(bitPattern: UInt(address))
        // Safety: base is the ring's non-zero address and the header is inside it, as the comment above says.
        unsafe attachment.header = base.map { unsafe $0.assumingMemoryBound(to: WebCore.CARingBufferBoundsStorage.self) }
        // Safety: the channels start after the header, inside the ring, as the comment above says.
        unsafe attachment.channels = base.map { unsafe $0.advanced(by: ringHeaderByteCount).assumingMemoryBound(to: UInt8.self) }
        let channelsByteCount = capacityBytes &* UInt64(channelCount)
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.channelsByteCount = channelsByteCount
        // Safety: returns the attachment, whose pointers stay valid while its owner keeps the ring, as above.
        return unsafe attachment
    }
}

#if ENABLE_MEDIA_STREAM
extension MicrophoneSink {
    // A producer's ring, the semaphore signalled for each chunk of frameChunkSize frames stored, and that frame chunk size,
    // which the sink keeps until it is invalidated (AudioCaptureSink::attachRing()).
    @_spi(WebKitGPU)
    public func attach(ring: SharedAudioProducerRing, semaphore: AudioSemaphoreRight, frameChunkSize: UInt64) {
        // Safety: the attachment points into the ring's memory, which this function holds, then ringOwners keeps.
        var attachment = unsafe ring.attachment
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.semaphore = semaphore.port
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.frameChunkSize = frameChunkSize
        guard let sink = captureSink(identifier) else {
            return
        }
        // Safety: the sink stores the attachment, whose memory ringOwners keeps until the sink is invalidated.
        unsafe sink.attachRing(attachment)
        ringOwners = (ring, semaphore)
    }
}
#endif

// A remote destination's frame counter: the first 4 bytes of memory mapped read-write, to which its IO thread adds each
// quantum's frames, as an atomic. None unless the mapping is writable, 4-byte aligned and holds them.
private func frameCounterAttachment(_ memory: SharedMemoryMapping?) -> (UnsafeMutablePointer<UInt32>?, UInt64) {
    guard let memory, memory.isWritable, memory.size >= 4, memory.address & 3 == 0 else {
        return (nil, 0)
    }
    // Safety: the mapping's address isn't 0, and its first 4 bytes are writable.
    let counter = unsafe UnsafeMutableRawPointer(bitPattern: UInt(memory.address))?.assumingMemoryBound(to: UInt32.self)
    // Safety: the counter points at the first 4 bytes of the mapping, which frameCounterOwner keeps writable.
    return unsafe (counter, 4)
}

extension OutputUnit {
    // While stopped: the ring a remote destination plays out (or none), the shared counter it adds each quantum's frames
    // to (or none) and the semaphore it signals after each quantum (or none), which the unit keeps until the next attach.
    func attachRemoteDestinationRing(_ ring: SharedAudioRing?, _ frameCounter: SharedMemoryMapping?, _ semaphore: AudioSemaphoreRight?) {
        precondition((kind == .remoteDestination || kind == .genericOutputForTesting) && !isRunning)
        // Safety: the attachment points into the ring's memory, which ringOwner keeps mapped, set below.
        var attachment = unsafe ring?.attachment ?? WebCore.AudioOutputUnitRingAttachment()
        // Safety: the counter points into the mapping that frameCounterOwner keeps, set below.
        let (counter, counterByteCount) = unsafe frameCounterAttachment(frameCounter)
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.frameCounter = counter
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.frameCounterByteCount = counterByteCount
        let port = semaphore?.port ?? 0
        // Safety: only stores a plain value into the local attachment.
        unsafe attachment.semaphore = port
        // Safety: only reads the local attachment, and traps unless its header, channels and counter fit.
        unsafe checkRingAttachment(attachment)
        withStoppedRenderState { reference in
            // Safety: the unit is stopped (checked above), so no IO thread reads the state.
            unsafe reference.state.pointee.ring = attachment
        }
        ringOwner = ring
        frameCounterOwner = frameCounter
        semaphoreOwner = semaphore
    }
}

func trackPlayout(_ identifier: UInt64) -> TrackPlayout? {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    return unsafe trackPlayouts[identifier]
}

// RemoteAudioMediaStreamTrackRendererInternalUnitManagerUnit's playout (WebCore::AudioTrackPlayout), without a ring until
// it attaches one (audioUnitAttachRing()).
@_expose(Cxx)
func audioTrackPlayoutCreate() -> UInt64 {
    precondition(WTF.isMainThread())
    let identifier = lastOutputUnitIdentifier.wrappingAdd(1, ordering: .relaxed).newValue
    // Safety: main thread only, checked above.
    unsafe trackPlayouts[identifier] = TrackPlayout()
    return identifier
}

// Its ring goes first: the units that still hold the track play out silence.
@_expose(Cxx)
func audioTrackPlayoutDestroy(_ identifier: UInt64) {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    guard let track = unsafe trackPlayouts.removeValue(forKey: identifier) else {
        return
    }
    // Safety: an empty attachment holds no pointers, and attachRing waits for any render callback to finish.
    unsafe track.attachRing(WebCore.AudioOutputUnitRingAttachment())
}

// MARK: Capture units

// Safety: only the main thread accesses it, which each accessor below checks.
nonisolated(unsafe) private var captureUnits: [UInt64: CaptureUnit] = [:]

func addCaptureUnit(_ unit: CaptureUnit) -> UInt64 {
    precondition(WTF.isMainThread())
    let identifier = lastOutputUnitIdentifier.wrappingAdd(1, ordering: .relaxed).newValue
    // Safety: main thread only, checked above.
    unsafe captureUnits[identifier] = unit
    return identifier
}

func captureUnit(_ identifier: UInt64) -> CaptureUnit? {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    return unsafe captureUnits[identifier]
}

func removeCaptureUnit(_ identifier: UInt64) -> CaptureUnit? {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    return unsafe captureUnits.removeValue(forKey: identifier)
}

// What a capture unit's speaker callback renders from, published by the main thread and taken by the IO thread without
// waiting (the hand-off): the track playout it plays out, if any. The snapshot keeps the track alive.
@unsafe struct CaptureSnapshot: ~Copyable {
    let speakerTrack: UnsafeMutablePointer<TrackPlayoutState>?
    let speakerTrackOwner: Unmanaged<TrackPlayout>?
}

// The capture unit's state's capture fields, on the main thread while the unit is stopped (AudioCaptureUnit.swift).
extension RenderStateReference {
    // Microphone buffers for bufferCount buffers of byteCount bytes, in one flat buffer as WebAudioBufferList's, freeing the
    // previous ones.
    func allocateMicrophoneBuffers(bufferCount: Int, byteCount: Int, channelsPerBuffer: UInt32) {
        freeMicrophoneBuffers()
        precondition(bufferCount > 0 && bufferCount <= 1024 && byteCount >= 0 && byteCount <= Int(UInt32.max))
        let (flatByteCount, overflow) = bufferCount.multipliedReportingOverflow(by: byteCount)
        precondition(!overflow)
        // Safety: allocates room for the count and bufferCount AudioBuffers, freed in freeMicrophoneBuffers().
        let list = unsafe UnsafeMutableRawPointer.allocate(
            byteCount: 8 &+ bufferCount &* MemoryLayout<AudioBuffer>.stride,
            alignment: 16
        ).assumingMemoryBound(to: AudioBufferList.self)
        // Safety: list was allocated above, and the count matches the buffers initialized below.
        unsafe list.pointee.mNumberBuffers = UInt32(bufferCount)
        let data = UnsafeMutableRawPointer.allocate(byteCount: flatByteCount == 0 ? 1 : flatByteCount, alignment: 16)
        // Safety: data was allocated above with at least flatByteCount bytes.
        unsafe data.initializeMemory(as: UInt8.self, repeating: 0, count: flatByteCount)
        // Safety: the unit is stopped, so no IO thread reads the state, as the extension's comment says.
        unsafe state.pointee.microphoneList = list
        // Safety: see above.
        unsafe state.pointee.microphoneData = data
        // Safety: see above.
        unsafe state.pointee.microphoneBufferByteCount = byteCount
        // Safety: see above.
        unsafe state.pointee.microphoneChannelsPerBuffer = channelsPerBuffer
        // Safety: the buffers follow the 8-byte header, in the room for bufferCount buffers allocated above.
        let buffers = unsafe UnsafeMutableRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
        var index = 0
        while index < bufferCount {
            // Safety: index < bufferCount, so the buffer is inside the list allocated above.
            unsafe buffers.advanced(by: index).initialize(to: AudioBuffer())
            index &+= 1
        }
        // Safety: the list and data were set above, and the unit is stopped.
        unsafe resetMicrophoneBuffers(state)
    }

    func freeMicrophoneBuffers() {
        // Safety: state is live, and the unit is stopped.
        guard let list = unsafe state.pointee.microphoneList, let data = unsafe state.pointee.microphoneData else {
            return
        }
        // Safety: data was allocated by allocateMicrophoneBuffers(), freed once, as the fields are cleared below.
        unsafe data.deallocate()
        // Safety: list was allocated by allocateMicrophoneBuffers(), freed once, as the fields are cleared below.
        unsafe UnsafeMutableRawPointer(list).deallocate()
        // Safety: the unit is stopped, so no IO thread reads the state, as the extension's comment says.
        unsafe state.pointee.microphoneList = nil
        // Safety: see above.
        unsafe state.pointee.microphoneData = nil
        // Safety: see above.
        unsafe state.pointee.microphoneBufferByteCount = 0
    }

    func setCaptureRender(_ function: CaptureRenderFunction, target: UnsafeMutableRawPointer) {
        // Safety: the unit is stopped, so no IO thread reads the state, as the extension's comment says.
        unsafe state.pointee.captureRender = function
        // Safety: see above.
        unsafe state.pointee.captureRenderTarget = target
    }

    func setMicrophoneFormat(_ format: AudioStreamBasicDescription) {
        // Safety: the unit is stopped, so no IO thread reads the state, as the extension's comment says.
        unsafe state.pointee.microphoneFormat = format
        // Safety: see above.
        unsafe state.pointee.microphonePCMFormat = caAudioStreamDescriptionFormat(format)
    }

    func setMicrophoneTiming(sampleRate: Float64, dtsConversionRatio: Float64) {
        // Safety: the unit is stopped, so no IO thread reads the state, as the extension's comment says.
        unsafe state.pointee.microphoneSampleRate = sampleRate
        // Safety: see above.
        unsafe state.pointee.dtsConversionRatio = dtsConversionRatio
    }

    func setSpeakerBytesPerFrame(_ bytesPerFrame: UInt64) {
        // Safety: the unit is stopped, so no IO thread reads the state, as the extension's comment says.
        unsafe state.pointee.speakerBytesPerFrame = bytesPerFrame
    }

    func setCxxDeliveryContext(_ context: UnsafeMutableRawPointer?) {
        // Safety: the unit is stopped, so no IO thread reads the state, as the extension's comment says.
        unsafe state.pointee.cxxDeliveryContext = context
    }

    // The main thread's switches, which the IO thread reads at each quantum.
    func setProducingMicrophoneSamples(_ value: Bool) {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.isProducingMicrophoneSamples.store(value, ordering: .releasing)
    }

    func setReconfiguring(_ value: Bool) {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.isReconfiguring.store(value, ordering: .releasing)
    }

    // The speaker callback asks the main thread to tell the speaker's producer once, then outputs silence until the main
    // thread has.
    func speakerWillStart() {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.speakerStartAcknowledged.store(false, ordering: .releasing)
        // Safety: see above.
        unsafe state.pointee.speakerStartPending.store(true, ordering: .releasing)
    }

    func acknowledgeSpeakerStart() {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.speakerStartAcknowledged.store(true, ordering: .releasing)
    }

    var microphoneProcCount: UInt64 {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.microphoneProcCount.load(ordering: .relaxed)
    }

    func resetMicrophoneProcCount() {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.microphoneProcCount.store(0, ordering: .relaxed)
    }

    // 0, or failedRenderFlag and the frame count of the first quantum the microphone buffer was too small for, which the
    // next unit provides for.
    var failedRenderFrames: UInt64 {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.failedRenderFrames.load(ordering: .acquiring)
    }

    // Main thread only: publishes the track the speaker callback plays out.
    func publishSnapshot(speakerTrack: TrackPlayout?) {
        let snapshot = UnsafeMutablePointer<CaptureSnapshot>.allocate(capacity: 1)
        // Safety: snapshot was allocated above for one CaptureSnapshot, uninitialized, so this is its first write.
        unsafe snapshot.initialize(
            to: CaptureSnapshot(
                speakerTrack: speakerTrack?.state,
                // Safety: the +1 retain is balanced by freeSpeakerSnapshot(), which releases the owner once.
                speakerTrackOwner: speakerTrack.map { unsafe Unmanaged.passRetained($0) }
            )
        )
        // Safety: main thread only, as the comment above says; freeSpeakerSnapshot() frees the snapshot once retired.
        unsafe publish(&state.pointee.speakerMailbox, UnsafeMutableRawPointer(snapshot), freeSpeakerSnapshot)
    }

    // Main thread only: publishes what the microphone callback does with each quantum besides counting it.
    func publishMicrophoneSnapshot(gain: Float, appliesGain: Bool, deliversToCxx: Bool, sinks: [CaptureSink]) {
        let snapshot = UnsafeMutablePointer<MicrophoneSnapshot>.allocate(capacity: 1)
        let states = sinks.isEmpty ? nil : UnsafeMutablePointer<UnsafeMutablePointer<CaptureSinkState>>.allocate(capacity: sinks.count)
        let owners = sinks.isEmpty ? nil : UnsafeMutablePointer<Unmanaged<CaptureSink>>.allocate(capacity: sinks.count)
        var index = 0
        while index < sinks.count {
            // Safety: index < sinks.count, the capacity allocated above, and the slot is uninitialized.
            unsafe states?.advanced(by: index).initialize(to: sinks[index].state)
            // Safety: see above; the +1 retain is balanced by freeMicrophoneSnapshot().
            unsafe owners?.advanced(by: index).initialize(to: Unmanaged.passRetained(sinks[index]))
            index += 1
        }
        // Safety: snapshot was allocated above for one MicrophoneSnapshot, uninitialized, so this is its first write.
        unsafe snapshot.initialize(
            to: MicrophoneSnapshot(
                gain: gain,
                gainAsDouble: Double(gain),
                appliesGain: appliesGain,
                deliversToCxx: deliversToCxx,
                sinkCount: sinks.count,
                sinks: states,
                sinkOwners: owners
            )
        )
        // Safety: main thread only, as the comment above says; freeMicrophoneSnapshot() frees it once retired.
        unsafe publish(&state.pointee.microphoneMailbox, UnsafeMutableRawPointer(snapshot), freeMicrophoneSnapshot)
    }

    func armFirstMicrophoneQuantum() {
        // Safety: state is live until freeRenderState(), and this only accesses an atomic.
        unsafe state.pointee.isFirstMicrophoneQuantumArmed.store(true, ordering: .releasing)
    }

    func collectRetiredSnapshots() {
        // Safety: main thread only: frees the retired snapshot, which the IO thread no longer uses.
        unsafe collectRetired(&state.pointee.speakerMailbox, freeSpeakerSnapshot)
        // Safety: see above.
        unsafe collectRetired(&state.pointee.microphoneMailbox, freeMicrophoneSnapshot)
    }

    // Once the unit stopped, so no IO thread holds a snapshot: frees them all.
    func freeSnapshotsWhileStopped() {
        // Safety: the unit is stopped, so no IO thread holds a snapshot, as the comment above says.
        unsafe freeAll(&state.pointee.speakerMailbox, freeSpeakerSnapshot)
        // Safety: see above.
        unsafe freeAll(&state.pointee.microphoneMailbox, freeMicrophoneSnapshot)
    }

    // Once the unit stopped: hands the IO threads' snapshots back as the pending ones, so the next start renders from them.
    func returnCurrentSnapshotsWhileStopped() {
        // Safety: the unit is stopped, so no IO thread holds a snapshot, as the comment above says.
        unsafe returnCurrent(&state.pointee.speakerMailbox, freeSpeakerSnapshot)
        // Safety: see above.
        unsafe returnCurrent(&state.pointee.microphoneMailbox, freeMicrophoneSnapshot)
    }
}

private func publish(_ mailbox: inout SnapshotMailbox, _ snapshot: UnsafeMutableRawPointer, _ free: (UnsafeMutableRawPointer) -> Void) {
    // Safety: main thread only: frees the retired snapshot, which the IO thread no longer uses.
    unsafe collectRetired(&mailbox, free)
    // Safety: an atomic exchange; the snapshot it returns was published and never taken by the IO thread.
    if let unseen = unsafe mailbox.pending.exchange(snapshot, ordering: .acquiringAndReleasing) {
        // Safety: unseen was never taken by the IO thread, so only this thread has it, and it is freed once.
        unsafe free(unseen)
    }
}

private func collectRetired(_ mailbox: inout SnapshotMailbox, _ free: (UnsafeMutableRawPointer) -> Void) {
    // Safety: an atomic exchange; the IO thread retired this snapshot and does not use it again.
    if let retired = unsafe mailbox.retired.exchange(nil, ordering: .acquiring) {
        // Safety: retired is no longer used by the IO thread, so only this thread has it, and it is freed once.
        unsafe free(retired)
    }
}

private func freeAll(_ mailbox: inout SnapshotMailbox, _ free: (UnsafeMutableRawPointer) -> Void) {
    // Safety: main thread only: frees the retired snapshot, which the IO thread no longer uses.
    unsafe collectRetired(&mailbox, free)
    // Safety: an atomic exchange; no IO thread is running, so this thread takes the pending snapshot.
    if let pending = unsafe mailbox.pending.exchange(nil, ordering: .acquiring) {
        // Safety: this thread has the only reference to pending, which is freed once.
        unsafe free(pending)
    }
    // Safety: no IO thread is running, so this thread owns current.
    if let current = unsafe mailbox.current {
        // Safety: see above.
        unsafe mailbox.current = nil
        // Safety: current was cleared above, so it is freed once.
        unsafe free(current)
    }
}

private func returnCurrent(_ mailbox: inout SnapshotMailbox, _ free: (UnsafeMutableRawPointer) -> Void) {
    // Safety: main thread only: frees the retired snapshot, which the IO thread no longer uses.
    unsafe collectRetired(&mailbox, free)
    // Safety: no IO thread is running, so this thread owns current.
    guard let current = unsafe mailbox.current else {
        return
    }
    // Safety: see above.
    unsafe mailbox.current = nil
    // Safety: an atomic load; no IO thread is running.
    if unsafe mailbox.pending.load(ordering: .acquiring) == nil {
        // Safety: this thread owns current, and hands it back as the pending snapshot.
        unsafe mailbox.pending.store(current, ordering: .releasing)
    } else {
        // Safety: pending is taken, so this thread owns current and frees it once.
        unsafe free(current)
    }
}

// IO thread only, wait-free: takes a published snapshot once the main thread has freed the one retired before.
@inline(__always)
private func takePublished(_ mailbox: inout SnapshotMailbox) {
    // Safety: IO thread only; an atomic load.
    if unsafe mailbox.retired.load(ordering: .acquiring) != nil {
        return
    }
    // Safety: IO thread only; an atomic exchange that takes the pending snapshot.
    guard let next = unsafe mailbox.pending.exchange(nil, ordering: .acquiring) else {
        return
    }
    // Safety: current is the IO thread's while the unit runs, as its declaration says.
    if let current = unsafe mailbox.current {
        // Safety: hands the old current to the main thread, which frees it, as the declaration says.
        unsafe mailbox.retired.store(current, ordering: .releasing)
    }
    // Safety: current is the IO thread's, as above.
    unsafe mailbox.current = next
}

// AudioSampleBufferList::reset(): every microphone buffer back to its place in the flat buffer and its capacity, in case
// the last render moved it.
@inline(__always)
private func resetMicrophoneBuffers(_ state: UnsafeMutablePointer<OutputRenderState>) {
    // Safety: state is live and the microphone buffers are set, which this guard checks.
    guard let list = unsafe state.pointee.microphoneList, let data = unsafe state.pointee.microphoneData else {
        preconditionFailure()
    }
    // Safety: state is live, and the unit is stopped or this runs on the IO thread that owns these fields.
    let byteCount = unsafe state.pointee.microphoneBufferByteCount
    // Safety: see above.
    let channels = unsafe state.pointee.microphoneChannelsPerBuffer
    // Safety: the buffers follow the 8-byte header, in the list allocated by allocateMicrophoneBuffers().
    let buffers = unsafe UnsafeMutableRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
    var index = 0
    // Safety: list is the allocation made by allocateMicrophoneBuffers(), which is live.
    while index < Int(unsafe list.pointee.mNumberBuffers) {
        // Safety: index < mNumberBuffers, so the buffer is inside the list.
        unsafe buffers.advanced(by: index).pointee.mNumberChannels = channels
        // Safety: see above.
        unsafe buffers.advanced(by: index).pointee.mDataByteSize = UInt32(truncatingIfNeeded: byteCount)
        // Safety: index < mNumberBuffers, and data has mNumberBuffers * byteCount bytes, as allocated.
        unsafe buffers.advanced(by: index).pointee.mData = data.advanced(by: index &* byteCount)
        index &+= 1
    }
}

var failedRenderFlag: UInt64 { 1 << 32 }

private func freeSpeakerSnapshot(_ raw: UnsafeMutableRawPointer) {
    // Safety: raw is the CaptureSnapshot that publishSnapshot allocated and initialized, freed here once.
    let snapshot = unsafe raw.assumingMemoryBound(to: CaptureSnapshot.self)
    // Safety: releases the +1 that publishSnapshot took, once.
    unsafe snapshot.pointee.speakerTrackOwner?.release()
    // Safety: see above.
    unsafe snapshot.deinitialize(count: 1)
    // Safety: see above.
    unsafe snapshot.deallocate()
}

private func freeMicrophoneSnapshot(_ raw: UnsafeMutableRawPointer) {
    // Safety: raw is the MicrophoneSnapshot that publishMicrophoneSnapshot allocated and initialized, freed here once.
    let snapshot = unsafe raw.assumingMemoryBound(to: MicrophoneSnapshot.self)
    var index = 0
    // Safety: reads sinkCount of the live snapshot.
    while index < (unsafe snapshot.pointee.sinkCount) {
        // Safety: index < sinkCount, the capacity allocated, and this releases the +1 taken there, once.
        unsafe snapshot.pointee.sinkOwners?.advanced(by: index).pointee.release()
        index += 1
    }
    // Safety: the arrays were allocated by publishMicrophoneSnapshot, and are freed here once.
    unsafe snapshot.pointee.sinks?.deallocate()
    // Safety: see above.
    unsafe snapshot.pointee.sinkOwners?.deallocate()
    // Safety: see above.
    unsafe snapshot.deinitialize(count: 1)
    // Safety: see above.
    unsafe snapshot.deallocate()
}

// What the microphone callback does with each quantum besides counting it (AudioCaptureUnit.swift): the volume, whether
// it hands the quantum to the C++ observers, and the sinks it feeds. The snapshot keeps the sinks alive.
@unsafe struct MicrophoneSnapshot: ~Copyable {
    let gain: Float
    // The gain for Float64 samples, which the C++ widened from the Float32 one.
    let gainAsDouble: Double
    let appliesGain: Bool
    let deliversToCxx: Bool
    let sinkCount: Int
    let sinks: UnsafeMutablePointer<UnsafeMutablePointer<CaptureSinkState>>?
    let sinkOwners: UnsafeMutablePointer<Unmanaged<CaptureSink>>?
}


// MARK: Capture sinks

// What a GPU-process consumer of a capture source takes from each microphone quantum on the capture unit's IO thread,
// instead of an observer of the C++ fan-out (WebCore::AudioCaptureSink). A producer stores the quantum into a ring the web
// process reads and signals a semaphore for each chunk of frames, as UserMediaCaptureManagerProxy's source proxy did; a
// peak keeps the largest sample magnitude for the main thread, as CapturePreviewManager did. The main thread enables a
// sink while its source produces data.
@unsafe struct CaptureSinkState: ~Copyable {
    let isProducer: Bool
    // The format of the quanta a producer stores; it drops and counts the others, until the main thread gives it a ring in
    // the new format.
    let format: AudioStreamBasicDescription
    let isEnabled = Atomic<Bool>(false)
    // Safety: only builds the attachment, whose pointers are null until a ring is attached.
    var ring = unsafe WebCore.AudioOutputUnitRingAttachment()
    // The IO thread's: the store's bounds, where it writes, and the frames it hasn't signalled a chunk for.
    var storeBounds = WebCore.CARingBufferBounds()
    var writeOffset: UInt64 = 0
    var remainingFrameCount: UInt64 = 0
    var hasStarted = false
    // The MediaTime of the first frame stored, which the main thread reads once startTimeIsSet.
    var startTimeValue: Int64 = 0
    var startTimeScale: UInt32 = 0
    let startTimeIsSet = Atomic<Bool>(false)
    let droppedQuantumCount = Atomic<UInt64>(0)
    // A peak's: the largest magnitude, as the bits of a Float32 between 0 and infinity.
    let peakBits = Atomic<UInt32>(0)
    // Held by the IO thread while a producer writes the ring, and by the main thread while it takes the ring away.
    let isFeeding = Atomic<Bool>(false)
}

// A sink on the main thread. Its state lives until the last of its owner (the table) and the microphone snapshots that
// hold it lets go.
@safe final class CaptureSink {
    fileprivate let state: UnsafeMutablePointer<CaptureSinkState>
    // Whether a capture unit feeds it, after which its ring stays.
    var isAttachedToUnit = false
    private var reportedDroppedQuantumCount: UInt64 = 0

    init(isProducer: Bool, format: AudioStreamBasicDescription) {
        // Safety: allocates room for one CaptureSinkState, initialized next and freed once in deinit.
        unsafe state = UnsafeMutablePointer<CaptureSinkState>.allocate(capacity: 1)
        // Safety: state was allocated above for one CaptureSinkState and is uninitialized, so this is its first write.
        unsafe state.initialize(to: CaptureSinkState(isProducer: isProducer, format: format))
    }

    deinit {
        // Safety: state is the allocation made in init, freed here once when the last owner lets go.
        unsafe state.deinitialize(count: 1)
        // Safety: see above.
        unsafe state.deallocate()
    }

    var isProducer: Bool {
        // Safety: state is live until deinit, and isProducer never changes.
        unsafe state.pointee.isProducer
    }

    // A producer's ring, frame chunk size and semaphore, before a unit feeds it. Traps unless the attachment's memory covers
    // what the producer writes.
    func attachRing(_ attachment: WebCore.AudioOutputUnitRingAttachment) {
        precondition(WTF.isMainThread() && isProducer && !isAttachedToUnit)
        // Safety: only reads the attachment, and traps unless its header, channels and counter fit.
        unsafe checkRingAttachment(attachment)
        // Safety: only compares the header with nil.
        precondition(unsafe attachment.header != nil && attachment.frameChunkSize != 0)
        // Safety: no unit feeds the ring yet (checked above), so no IO thread reads the state.
        unsafe state.pointee.ring = attachment
        // Safety: see above.
        unsafe state.pointee.ring.frameCounter = nil
    }

    // Before the ring's memory or semaphore goes: waits for the IO thread to finish a write, as the C++ observer's removal
    // waited for the fan-out's lock. The producer then stores nothing.
    func detachRing() {
        precondition(WTF.isMainThread())
        // Safety: state is live until deinit, and this only accesses an atomic.
        while unsafe state.pointee.isFeeding.exchange(true, ordering: .acquiring) {
            sched_yield()
        }
        // Safety: this thread holds isFeeding, so the IO thread does not read the ring.
        unsafe state.pointee.ring = WebCore.AudioOutputUnitRingAttachment()
        // Safety: only releases isFeeding, which this thread holds.
        unsafe state.pointee.isFeeding.store(false, ordering: .releasing)
    }

    func setEnabled(_ value: Bool) {
        // Safety: state is live until deinit, and this only accesses an atomic.
        unsafe state.pointee.isEnabled.store(value, ordering: .releasing)
    }

    func status() -> WebCore.AudioCaptureSinkStatus {
        var status = WebCore.AudioCaptureSinkStatus()
        // Safety: state is live until deinit, and this only accesses an atomic.
        if unsafe state.pointee.startTimeIsSet.load(ordering: .acquiring) {
            status.hasStartTime = true
            // Safety: startTimeIsSet was loaded true with acquire, so the start time is final and visible.
            status.startTimeValue = unsafe state.pointee.startTimeValue
            // Safety: see above.
            status.startTimeScale = unsafe state.pointee.startTimeScale
        }
        // Safety: state is live until deinit, and this only accesses an atomic.
        status.droppedQuantumCount = unsafe state.pointee.droppedQuantumCount.load(ordering: .relaxed)
        return status
    }

    // The quanta dropped since the last call.
    func takeNewDroppedQuantumCount() -> UInt64 {
        // Safety: state is live until deinit, and this only accesses an atomic.
        let count = unsafe state.pointee.droppedQuantumCount.load(ordering: .relaxed)
        defer {
            reportedDroppedQuantumCount = count
        }
        return count &- reportedDroppedQuantumCount
    }

    // The largest magnitude since the last call.
    func takePeak() -> Float {
        // Safety: state is live until deinit, and this only accesses an atomic.
        Float(bitPattern: unsafe state.pointee.peakBits.exchange(0, ordering: .relaxed))
    }
}

// Safety: only the main thread accesses it, which each accessor checks.
nonisolated(unsafe) private var captureSinks: [UInt64: CaptureSink] = [:]

func addCaptureSink(_ sink: CaptureSink) -> UInt64 {
    precondition(WTF.isMainThread())
    let identifier = lastOutputUnitIdentifier.wrappingAdd(1, ordering: .relaxed).newValue
    // Safety: main thread only, checked above.
    unsafe captureSinks[identifier] = sink
    return identifier
}

func captureSink(_ identifier: UInt64) -> CaptureSink? {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    return unsafe captureSinks[identifier]
}

func removeCaptureSink(_ identifier: UInt64) -> CaptureSink? {
    precondition(WTF.isMainThread())
    // Safety: main thread only, checked above.
    return unsafe captureSinks.removeValue(forKey: identifier)
}

private func formatsMatch(_ a: AudioStreamBasicDescription, _ b: AudioStreamBasicDescription) -> Bool {
    a.mSampleRate == b.mSampleRate && a.mFormatID == b.mFormatID && a.mFormatFlags == b.mFormatFlags
        && a.mBytesPerPacket == b.mBytesPerPacket && a.mFramesPerPacket == b.mFramesPerPacket
        && a.mBytesPerFrame == b.mBytesPerFrame && a.mChannelsPerFrame == b.mChannelsPerFrame
        && a.mBitsPerChannel == b.mBitsPerChannel
}

// MARK: Attaching what a stopped unit renders from

// Traps unless the attachment's memory covers what the unit will read and write, aligned for its atomics.
private func checkRingAttachment(_ attachment: WebCore.AudioOutputUnitRingAttachment) {
    // Safety: only reads fields of the attachment, a plain struct value.
    let geometry = unsafe attachment.geometry
    // Safety: see above.
    let channels = unsafe attachment.channels
    // Safety: see above.
    let channelsByteCount = unsafe attachment.channelsByteCount
    // Safety: see above.
    let frameCounterByteCount = unsafe attachment.frameCounterByteCount
    // Safety: only reads the header pointer, which is checked below.
    if let header = unsafe attachment.header {
        // Safety: only checks the header pointer's alignment, without dereferencing it.
        _ = unsafe checkRingHeader(UnsafeRawPointer(header), ringHeaderByteCount)
        let (byteCount, overflow) = geometry.capacityBytes.multipliedReportingOverflow(by: UInt64(geometry.channelCount))
        precondition(!overflow && byteCount <= channelsByteCount && channelsByteCount <= UInt64(Int.max))
        // Safety: only compares channels with nil.
        precondition(unsafe channels != nil || channelsByteCount == 0)
    }
    // Safety: only reads the counter pointer, whose alignment is checked below.
    if let counter = unsafe attachment.frameCounter {
        precondition(frameCounterByteCount % 4 == 0)
        precondition(Int(bitPattern: UnsafeRawPointer(counter)) & 3 == 0)
    }
}

// What a unit renders from or delivers to:
// - a remote destination's ring, frame counter and semaphore (WebCore::AudioOutputUnit::attachRing());
// - a track renderer's track playout, by identifier (WebCore::AudioOutputUnit::attachTrackPlayout());
// - a track playout's ring and semaphore (WebCore::AudioTrackPlayout::attachRing());
// - a capture producer sink's ring, which it writes, and semaphore (WebCore::AudioCaptureSink::attachRing());
// - the C++ that a capture controller's units deliver their microphone's quanta to
//   (WebCore::attachAudioCaptureDeliveryContext()).
// The caller keeps their memory and the semaphore alive until it attaches others or destroys the unit. A ring without a
// header is no ring.
@_expose(Cxx)
func audioUnitAttachRing(_ identifier: UInt64, _ attachment: WebCore.AudioOutputUnitRingAttachment) {
    if let track = trackPlayout(identifier) {
        // Safety: only reads the attachment, and traps unless its claimed sizes fit the geometry and its pointers are aligned.
        unsafe checkRingAttachment(attachment)
        // Safety: the caller keeps the attachment's memory and semaphore alive until it attaches others, as above.
        unsafe track.attachRing(attachment)
        return
    }
    if let sink = captureSink(identifier) {
        // Safety: the caller keeps the attachment's memory and semaphore alive until it attaches others, as above.
        unsafe sink.attachRing(attachment)
        return
    }
#if ENABLE_MEDIA_STREAM
    // Safety: only converts the pointer to an integer, which is stored.
    if setAudioCaptureControllerDeliveryContext(identifier, UInt(bitPattern: unsafe attachment.cxxDeliveryContext)) {
        return
    }
#endif
    // Safety: only reads a field of the attachment.
    if unsafe attachment.trackPlayoutIdentifier != 0 {
        // Safety: see above.
        guard let unit = outputUnit(identifier), let track = trackPlayout(unsafe attachment.trackPlayoutIdentifier) else {
            return
        }
        unit.attachTrackPlayout(track)
        return
    }
    // Safety: only reads the attachment, and traps unless its claimed sizes fit the geometry and its pointers are aligned.
    unsafe checkRingAttachment(attachment)
    // Safety: copies the attachment, whose pointers stay valid as the comment above says.
    var ring = unsafe attachment
    // Safety: see above.
    if unsafe ring.frameCounterByteCount == 0 {
        // Safety: only stores a plain value into the local attachment.
        unsafe ring.frameCounter = nil
    }
    withStoppedOutputUnitRenderState(identifier) { reference in
        // Safety: the unit is stopped, so no IO thread reads the state, and the caller keeps the memory, as above.
        unsafe reference.state.pointee.ring = ring
    }
}

// Stores what a stopped track renderer renders from: a GPU-process playout or an in-process C++ render callback.
func setTrackRenderSource(
    _ reference: RenderStateReference,
    _ track: TrackPlayout?,
    _ cxxRender: AURenderCallback?,
    _ cxxRefCon: UnsafeMutableRawPointer?
) {
    // Safety: the unit is stopped, so no IO thread reads the state, which stays live until freed.
    unsafe reference.state.pointee.track = track?.state
    // Safety: see above.
    unsafe reference.state.pointee.cxxRender = cxxRender
    // Safety: see above.
    unsafe reference.state.pointee.cxxRefCon = cxxRefCon
}

// An in-process destination's, track renderer's or track renderer unit's C++ render callback
// (WebCore::AudioOutputUnit::attachRenderCallback(), WebCore::AudioTrackRendererUnit), before the unit first starts. A destination's unit calls it on its IO thread with refCon, so no Swift runs there; a track
// renderer's checks its timeline, calls it and clips. callback is an AURenderCallback.
@_expose(Cxx)
func audioOutputUnitAttachCxxRenderCallback(_ identifier: UInt64, _ callback: UnsafeRawPointer, _ refCon: UnsafeMutableRawPointer?) {
    // Safety: callback is an AURenderCallback, as the comment above says, and the bit cast keeps its type.
    let renderCallback = unsafe unsafeBitCast(callback, to: AURenderCallback.self)
#if ENABLE_MEDIA_STREAM
    // Safety: the C++ unit passes its render callback and refCon, and disposes the unit after the last callback.
    if unsafe setTrackRendererUnitCxxRenderCallback(identifier, renderCallback, refCon) {
        return
    }
#endif
    guard let unit = outputUnit(identifier) else {
        return
    }
    // Safety: see above.
    unsafe unit.setCxxRenderCallback(renderCallback, refCon)
}

// MARK: Render callbacks

// The render callback of a GPU-process audio destination (RemoteAudioDestination): plays out the ring the web process
// writes, then adds the quantum's frames to the shared counter and signals the semaphore, as RemoteAudioDestination::render()
// did.
func remoteDestinationRenderCallback(
    _ refCon: UnsafeMutableRawPointer,
    _ actionFlags: UnsafeMutablePointer<UInt32>,
    _ timeStamp: UnsafePointer<AudioTimeStamp>,
    _ busNumber: UInt32,
    _ frameCount: UInt32,
    _ ioData: UnsafeMutablePointer<AudioBufferList>?
) -> OSStatus {
    precondition(pthread_main_np() == 0)
    // Safety: refCon is the OutputRenderState that the unit installed, which stays live until the unit is disposed.
    let state = unsafe refCon.assumingMemoryBound(to: OutputRenderState.self)
    // Safety: state is live (refCon above), and this only accesses an atomic.
    precondition(!(unsafe state.pointee.isRendering.exchange(true, ordering: .acquiring)))
    // Safety: state is live (refCon above), and this callback holds isRendering.
    let status = unsafe renderRemoteDestination(state, frameCount, ioData)
    // Safety: only releases isRendering, which this callback holds.
    unsafe state.pointee.isRendering.store(false, ordering: .releasing)
    return status
}

private func renderRemoteDestination(
    _ state: UnsafeMutablePointer<OutputRenderState>,
    _ frameCount: UInt32,
    _ ioData: UnsafeMutablePointer<AudioBufferList>?
) -> OSStatus {
    // Safety: state is live (refCon above), and this callback holds isRendering.
    let ring = unsafe state.pointee.ring
    // Safety: only reads the header pointer.
    guard let header = unsafe ring.header else {
        return -1
    }
    // Safety: only unwraps ioData, which CoreAudio passes non-nil and live for the callback.
    guard let ioData = unsafe ioData else {
        preconditionFailure()
    }
    // Safety: header was checked when the ring was attached, and its owner keeps the memory mapped.
    let bounds = unsafe loadRingBounds(at: UnsafeRawPointer(header))
    // Safety: the attachment check only compared channelsByteCount with the geometry; the caller guarantees the channels cover that many bytes, which the owner keeps mapped.
    let channels = unsafe IOConstBytes(UnsafeRawPointer(ring.channels), Int(ring.channelsByteCount))
    // Safety: ioData is the AudioBufferList that CoreAudio passes the callback, live for it.
    var output = unsafe IOBufferList(ioData)
    // Safety: lastRenderedSamples has lastRenderedSampleCount * 4 bytes, allocated by makeRenderState().
    var lastRenderedSamples = unsafe IOBytes(
        state.pointee.lastRenderedSamples,
        state.pointee.lastRenderedSampleCount &* 4
    )
    // Safety: the views are checked, and this callback holds isRendering, so it alone uses startFrame.
    let rendered = unsafe renderRemoteDestinationQuantum(
        ring.geometry,
        bounds,
        channels,
        &output,
        &lastRenderedSamples,
        &state.pointee.startFrame,
        frameCount
    )
    // Safety: only reads the counter pointer.
    if let counter = unsafe ring.frameCounter {
        // Safety: the counter's alignment was checked at attach; the caller guarantees it is writable, and its owner keeps it mapped.
        _ = unsafe UnsafeMutableRawPointer(counter).assumingMemoryBound(to: Atomic<UInt32>.self).pointee.add(
            frameCount,
            ordering: .sequentiallyConsistent
        )
    }
    // Safety: only signals a mach semaphore that the unit's semaphoreOwner keeps; no memory of ours is touched.
    _ = unsafe semaphore_signal(ring.semaphore)
    return rendered ? 0 : -1
}

// The render callback of a GPU-process track renderer (RemoteAudioMediaStreamTrackRendererInternalUnitManagerUnit): checks
// the timeline, plays out the ring the web process writes and clips, as LocalAudioMediaStreamTrackRendererInternalUnit's
// render() and the manager unit's render() did. A timeline jump is an event for the main thread, which resets the track.
func trackRendererRenderCallback(
    _ refCon: UnsafeMutableRawPointer,
    _ actionFlags: UnsafeMutablePointer<UInt32>,
    _ timeStamp: UnsafePointer<AudioTimeStamp>,
    _ busNumber: UInt32,
    _ frameCount: UInt32,
    _ ioData: UnsafeMutablePointer<AudioBufferList>?
) -> OSStatus {
    precondition(pthread_main_np() == 0)
    // Safety: refCon is the OutputRenderState that the unit installed, which stays live until the unit is disposed.
    let state = unsafe refCon.assumingMemoryBound(to: OutputRenderState.self)
    // Safety: state is live (refCon above), and this only accesses an atomic.
    precondition(!(unsafe state.pointee.isRendering.exchange(true, ordering: .acquiring)))
    // Safety: state is live (refCon above), and this callback holds isRendering.
    unsafe checkTimeline(state, timeStamp.pointee.mSampleTime, frameCount)
    // Safety: only unwraps ioData and track, which this callback requires non-nil.
    guard let ioData = unsafe ioData, let track = unsafe state.pointee.track else {
        preconditionFailure()
    }
    // Safety: track is the TrackPlayoutState that the unit's track playout keeps alive, and ioData is CoreAudio's.
    let status = unsafe renderTrack(track, ioData, frameCount, actionFlags)
    // Safety: ioData is the AudioBufferList that CoreAudio passes the callback, live for it.
    unsafe clip(ioData, state.pointee.clipFormat)
    // Safety: only releases isRendering, which this callback holds.
    unsafe state.pointee.isRendering.store(false, ordering: .releasing)
    return status
}

// The render callback of an in-process track renderer: checks the timeline, calls the C++ render callback that mixes the
// track's sources, and clips. The call to C++ is the one indirect call of the IO path, and only in process.
func inProcessTrackRendererRenderCallback(
    _ refCon: UnsafeMutableRawPointer,
    _ actionFlags: UnsafeMutablePointer<UInt32>,
    _ timeStamp: UnsafePointer<AudioTimeStamp>,
    _ busNumber: UInt32,
    _ frameCount: UInt32,
    _ ioData: UnsafeMutablePointer<AudioBufferList>?
) -> OSStatus {
    precondition(pthread_main_np() == 0)
    // Safety: refCon is the OutputRenderState that the unit installed, which stays live until the unit is disposed.
    let state = unsafe refCon.assumingMemoryBound(to: OutputRenderState.self)
    // Safety: state is live (refCon above), and this only accesses an atomic.
    precondition(!(unsafe state.pointee.isRendering.exchange(true, ordering: .acquiring)))
    // Safety: state is live (refCon above), and this callback holds isRendering.
    unsafe checkTimeline(state, timeStamp.pointee.mSampleTime, frameCount)
    // Safety: only unwraps the render callback, its refCon and ioData, which this callback requires non-nil.
    guard let render = unsafe state.pointee.cxxRender, let cxxRefCon = unsafe state.pointee.cxxRefCon, let ioData = unsafe ioData else {
        preconditionFailure()
    }
    // Safety: render and cxxRefCon are the C++ unit's callback and refCon, which outlive the callbacks.
    let status = unsafe render(cxxRefCon, actionFlags, timeStamp, busNumber, frameCount, ioData)
    // Safety: ioData is the AudioBufferList that CoreAudio passes the callback, live for it.
    unsafe clip(ioData, state.pointee.clipFormat)
    // Safety: only releases isRendering, which this callback holds.
    unsafe state.pointee.isRendering.store(false, ordering: .releasing)
    return status
}

// LocalAudioMediaStreamTrackRendererInternalUnit::render()'s timeline check: a quantum that starts more than a quantum
// after the last one, or not after it, means the timeline jumped.
@inline(__always)
private func checkTimeline(_ state: UnsafeMutablePointer<OutputRenderState>, _ sampleTime: Float64, _ frameCount: UInt32) {
    // Safety: state is live (refCon above), and this callback holds isRendering.
    let lastSampleTime = unsafe state.pointee.lastSampleTime
    if lastSampleTime != 0
        && (float64(lastSampleTime &+ UInt64(2 &* frameCount)) < sampleTime || sampleTime <= float64(lastSampleTime))
    {
        // Safety: state is live (refCon above), and this callback holds isRendering.
        unsafe postEvent(state, AudioUnitEvent.timelineDiscontinuity)
    }
    // std::numeric_limits<Float64>::max().
    let isValid = sampleTime < 1.7976931348623157e308 - Float64(Int(frameCount)) && sampleTime >= 0
        && sampleTime < 18_446_744_073_709_551_616.0
    // Safety: state is live (refCon above), and this callback holds isRendering.
    unsafe state.pointee.lastSampleTime = isValid ? UInt64(sampleTime) : 0
}

// The C++ conversion of a uint64_t to a double: both halves convert exactly, so their sum rounds once, as the conversion
// does. Swift's Double(_: UInt64) is generic, which needs the Swift runtime at -Onone.
@inline(__always)
private func float64(_ value: UInt64) -> Float64 {
    Float64(Int(value >> 32)) * 4_294_967_296.0 + Float64(Int(value & 0xFFFF_FFFF))
}

// Clips Float32 or Float64 samples to [-1, 1] with vDSP, as the C++ did.
private func clip(_ ioData: UnsafeMutablePointer<AudioBufferList>, _ format: UInt8) {
    if format == TrackClipFormat.none {
        return
    }
    // Safety: ioData is the AudioBufferList that CoreAudio passes the callback, live for it.
    let bufferCount = Int(unsafe ioData.pointee.mNumberBuffers)
    // Safety: the buffers follow the 8-byte header, as CoreAudio lays out the list, bufferCount of them.
    let first = unsafe UnsafeMutableRawPointer(ioData).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
    var index = 0
    while index < bufferCount {
        // Safety: index < bufferCount, so the AudioBuffer is inside the list.
        let buffer = unsafe first.advanced(by: index).pointee
        // Safety: only reads mData, which the AudioBuffer says is valid.
        if let data = unsafe buffer.mData {
            if format == TrackClipFormat.float32 {
                var minimum: Float = -1
                var maximum: Float = 1
                // Safety: mData holds mDataByteSize bytes, as the AudioBuffer says, and is read and written in place.
                let samples = unsafe data.assumingMemoryBound(to: Float.self)
                // Safety: samples has mDataByteSize / 4 floats, as the AudioBuffer says; min and max are live locals.
                unsafe vDSP_vclip(samples, 1, &minimum, &maximum, samples, 1, vDSP_Length(buffer.mDataByteSize / 4))
            } else {
                var minimum: Double = -1
                var maximum: Double = 1
                // Safety: see above.
                let samples = unsafe data.assumingMemoryBound(to: Double.self)
                // Safety: samples has mDataByteSize / 8 doubles, as the AudioBuffer says; min and max are live locals.
                unsafe vDSP_vclipD(samples, 1, &minimum, &maximum, samples, 1, vDSP_Length(buffer.mDataByteSize / 8))
            }
        }
        index &+= 1
    }
}

// The manager unit's render(): plays out the track's ring into ioData and signals its semaphore for each chunk it asks for.
// Traps unless the track's ring covers what it reads. While the main thread changes the track, it outputs silence, as the
// C++'s speaker callback did when it couldn't take its lock.
private func renderTrack(
    _ track: UnsafeMutablePointer<TrackPlayoutState>,
    _ ioData: UnsafeMutablePointer<AudioBufferList>,
    _ frameCount: UInt32,
    _ actionFlags: UnsafeMutablePointer<UInt32>
) -> OSStatus {
    // Safety: ioData is the AudioBufferList that CoreAudio passes the callback, live for it.
    var output = unsafe IOBufferList(ioData)
    // Safety: track is live while the unit renders from it, and this only exchanges an atomic.
    if unsafe track.pointee.isRendering.exchange(true, ordering: .acquiring) {
        // Safety: track is live and bytesPerFrame is only read.
        let bytesPerFrame = unsafe track.pointee.bytesPerFrame
        zeroTrackOutput(&output, UInt64(frameCount) &* bytesPerFrame)
        // Safety: actionFlags is the pointer CoreAudio passes, live for the callback.
        unsafe actionFlags.pointee = silenceActionFlag
        return 0
    }
    // Safety: this callback holds track's isRendering, so the main thread does not change the ring.
    let ring = unsafe track.pointee.ring
    var signalCount: UInt64 = 0
    var fetched = false
    // Safety: only reads the header pointer.
    if let header = unsafe ring.header {
        // Safety: see above.
        let geometry = unsafe ring.geometry
        let (byteCount, overflow) = geometry.capacityBytes.multipliedReportingOverflow(by: UInt64(geometry.channelCount))
        // Safety: see above.
        let channelsByteCount = unsafe ring.channelsByteCount
        precondition(!overflow && byteCount <= channelsByteCount && channelsByteCount <= UInt64(Int.max))
        // Safety: header was checked when the ring was attached, and its owner keeps the memory mapped.
        let headerAddress = unsafe checkRingHeader(UnsafeRawPointer(header), ringHeaderByteCount)
        // Safety: see above.
        let bounds = unsafe loadRingBounds(at: headerAddress)
        // Safety: the checks above made the channels cover channelsByteCount bytes, which the owner keeps mapped.
        let channels = unsafe IOConstBytes(UnsafeRawPointer(ring.channels), Int(ring.channelsByteCount))
        // Safety: the views are checked, and this callback holds isRendering, so it alone uses the offsets.
        fetched = unsafe renderTrackQuantum(
            geometry,
            bounds,
            channels,
            &output,
            &track.pointee.readOffset,
            &track.pointee.generateOffset,
            &signalCount,
            UInt64(frameCount),
            track.pointee.frameChunkSize,
            track.pointee.bytesPerFrame
        )
    } else {
        // Not reached: a track renderer starts only once its track has a ring.
        // Safety: track is live and bytesPerFrame is only read.
        let bytesPerFrame = unsafe track.pointee.bytesPerFrame
        zeroTrackOutput(&output, UInt64(frameCount) &* bytesPerFrame)
    }
    if !fetched {
        // Safety: see above.
        unsafe actionFlags.pointee = silenceActionFlag
    }
    // Safety: only reads the semaphore of the attachment.
    let semaphore = unsafe ring.semaphore
    while signalCount > 0 {
        _ = semaphore_signal(semaphore)
        signalCount &-= 1
    }
    // Safety: only releases track's isRendering, which this callback holds.
    unsafe track.pointee.isRendering.store(false, ordering: .releasing)
    return fetched ? 0 : -1
}

// kAudioUnitRenderAction_OutputIsSilence.
private var silenceActionFlag: UInt32 { 1 << 4 }

// MARK: Capture callbacks

// The capture unit's microphone callback (CoreAudioCaptureUnit::processMicrophoneSamples()): renders the quantum into the
// unit's own buffers through AudioUnitRender() (or the mock's render function: the one indirect call of the GPU IO path),
// counts it, times it and, while the unit produces microphone samples, delivers it to the C++ observers. A buffer too small
// for the quantum is an event for the main thread, which reconfigures the unit.
func microphoneRenderCallback(
    _ refCon: UnsafeMutableRawPointer,
    _ actionFlags: UnsafeMutablePointer<UInt32>,
    _ timeStamp: UnsafePointer<AudioTimeStamp>,
    _ busNumber: UInt32,
    _ frameCount: UInt32,
    _ ioData: UnsafeMutablePointer<AudioBufferList>?
) -> OSStatus {
    precondition(pthread_main_np() == 0)
    // Safety: refCon is the OutputRenderState that the unit installed, which stays live until the unit is disposed.
    let state = unsafe refCon.assumingMemoryBound(to: OutputRenderState.self)
    // Safety: state is live (refCon above), and this only exchanges an atomic.
    precondition(!(unsafe state.pointee.isCapturing.exchange(true, ordering: .acquiring)))
    // Safety: this callback holds isCapturing, so it alone uses the capture fields.
    let status = unsafe captureMicrophone(state, actionFlags, timeStamp, busNumber, frameCount)
    // Safety: only releases isCapturing, which this callback holds.
    unsafe state.pointee.isCapturing.store(false, ordering: .releasing)
    return status
}

private func captureMicrophone(
    _ state: UnsafeMutablePointer<OutputRenderState>,
    _ actionFlags: UnsafeMutablePointer<UInt32>,
    _ timeStamp: UnsafePointer<AudioTimeStamp>,
    _ busNumber: UInt32,
    _ frameCount: UInt32
) -> OSStatus {
    // Safety: state is live (refCon above), and this only accesses an atomic.
    if unsafe state.pointee.isReconfiguring.load(ordering: .acquiring) {
        return 0
    }
    // Safety: only unwraps the capture render function, its target and the list, which are set before the unit starts.
    guard let render = unsafe state.pointee.captureRender, let target = unsafe state.pointee.captureRenderTarget,
        // Safety: only reads the list pointer, which the guard checks.
        let list = unsafe state.pointee.microphoneList
    else {
        preconditionFailure()
    }
    // Safety: the list and data were allocated before the unit started, and this callback holds isCapturing.
    unsafe resetMicrophoneBuffers(state)
    // The one indirect call of the GPU-process IO path: AudioUnitRender(), or the mock's render function.
    let status = unsafe render(target, actionFlags, timeStamp, busNumber, frameCount, list)
    if status != 0 {
        // kAudio_ParamError: the buffer might be too small for the preferred buffer size or sample rate.
        if status == -50
            // Safety: only an atomic compare-exchange on live state.
            && (unsafe state.pointee.failedRenderFrames.compareExchange(
                expected: 0,
                desired: failedRenderFlag | UInt64(frameCount),
                ordering: .acquiringAndReleasing
            ).exchanged)
        {
            // Safety: state is live, and posting an event is wait-free.
            unsafe postEvent(state, AudioUnitEvent.microphoneBufferTooSmall)
        }
        return status
    }
    // Safety: state is live (refCon above), and this only accesses an atomic.
    _ = unsafe state.pointee.microphoneProcCount.add(1, ordering: .relaxed)
    // Safety: state is live (refCon above), and this only accesses an atomic.
    if !(unsafe state.pointee.isProducingMicrophoneSamples.load(ordering: .acquiring)) {
        return 0
    }
    // Safety: only reads values from the live state and the timestamp.
    let times = unsafe audioCaptureTimes(
        timeStamp.pointee.mSampleTime,
        timeStamp.pointee.mHostTime,
        state.pointee.dtsConversionRatio,
        state.pointee.microphoneSampleRate
    )
    // Safety: IO thread only, which this callback is; takePublished uses the mailbox as its comment says.
    unsafe takePublished(&state.pointee.microphoneMailbox)
    // Until the main thread publishes a snapshot, which it does before the unit starts, the C++ observers get the quantum.
    var deliversToCxx = true
    // Safety: current is the IO thread's snapshot, which this callback uses until the next takePublished.
    if let raw = unsafe state.pointee.microphoneMailbox.current {
        // Safety: current is a published MicrophoneSnapshot, live until the main thread frees it once retired.
        let snapshot = unsafe raw.assumingMemoryBound(to: MicrophoneSnapshot.self)
        // Safety: see above.
        if unsafe snapshot.pointee.appliesGain {
            // Safety: list is the live microphone list, and the snapshot is live, as above.
            unsafe applyMicrophoneGain(list, state.pointee.microphonePCMFormat, snapshot.pointee.gain, snapshot.pointee.gainAsDouble)
        }
        // Safety: see above.
        deliversToCxx = unsafe snapshot.pointee.deliversToCxx
        var index = 0
        // Safety: see above.
        while index < (unsafe snapshot.pointee.sinkCount) {
            // Safety: index < sinkCount, so the sink pointer is inside the array the snapshot owns, live as above.
            guard let sink = unsafe snapshot.pointee.sinks?.advanced(by: index).pointee else {
                preconditionFailure()
            }
            // Safety: sink is a live CaptureSinkState that the snapshot keeps alive, and this only loads an atomic.
            if unsafe sink.pointee.isEnabled.load(ordering: .acquiring) {
                // Safety: see above.
                if unsafe sink.pointee.isProducer {
                    // Safety: sink is live as above, and this callback is the IO thread that feeds it.
                    unsafe feedProducer(state, sink, list, frameCount, times)
                } else {
                    // Safety: see above.
                    unsafe feedPeak(state, sink, list)
                }
            }
            index &+= 1
        }
    }
    // Safety: state is live (refCon above), and this only accesses an atomic.
    if unsafe state.pointee.isFirstMicrophoneQuantumArmed.exchange(false, ordering: .acquiringAndReleasing) {
        // Safety: state is live, and posting an event is wait-free.
        unsafe postEvent(state, AudioUnitEvent.firstMicrophoneQuantum)
    }
    // Safety: only reads the delivery context pointer.
    if deliversToCxx, let context = unsafe state.pointee.cxxDeliveryContext {
        // Safety: context is the C++ controller's, kept alive while it lives; list is the live microphone list.
        unsafe WebCore.deliverToCxxObservers(context, list, frameCount, times)
    }
    return 0
}

// AudioSampleBufferList::applyGain(): every whole sample of every buffer times gain, with vDSP for the floating-point
// formats, as the C++ did. Like the C++ in release, it leaves the other formats alone.
private func applyMicrophoneGain(_ list: UnsafeMutablePointer<AudioBufferList>, _ format: UInt32, _ gain: Float, _ gainAsDouble: Double) {
    // Safety: the buffers follow the 8-byte header of the live list, as CoreAudio lays it out.
    let buffers = unsafe UnsafeMutableRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
    var index = 0
    // Safety: reads mNumberBuffers of the live list.
    while index < Int(unsafe list.pointee.mNumberBuffers) {
        // Safety: index < mNumberBuffers, so the AudioBuffer is inside the list.
        let buffer = unsafe buffers.advanced(by: index).pointee
        // Safety: only reads a field of the AudioBuffer inside the list.
        let byteCount = Int(unsafe buffer.mDataByteSize)
        // Safety: see above.
        if let data = unsafe buffer.mData {
            if format == AudioStreamPCMFormat.float32.rawValue {
                var floatGain = gain
                // Safety: mData holds mDataByteSize bytes, as the AudioBuffer says, and is scaled in place.
                let samples = unsafe data.assumingMemoryBound(to: Float.self)
                // Safety: samples has byteCount / 4 floats, as the AudioBuffer says; floatGain is a live local.
                unsafe vDSP_vsmul(samples, 1, &floatGain, samples, 1, vDSP_Length(byteCount / 4))
            } else if format == AudioStreamPCMFormat.float64.rawValue {
                var doubleGain = gainAsDouble
                // Safety: see above.
                let samples = unsafe data.assumingMemoryBound(to: Double.self)
                // Safety: samples has byteCount / 8 doubles, as the AudioBuffer says; doubleGain is a live local.
                unsafe vDSP_vsmulD(samples, 1, &doubleGain, samples, 1, vDSP_Length(byteCount / 8))
            } else if format == AudioStreamPCMFormat.int16.rawValue {
                // Conversions through Int and bit patterns, as the generic ones need the Swift runtime at -Onone.
                var offset = 0
                while offset < byteCount & ~1 {
                    // Safety: offset + 2 <= byteCount (the loop bound), so the 2 bytes are inside the buffer.
                    let bits = unsafe data.loadUnaligned(fromByteOffset: offset, as: UInt16.self)
                    let value = fcvtzsInt32(Float(Int(truncatingIfNeeded: Int16(bitPattern: bits))) * gain)
                    // Safety: see above.
                    unsafe data.storeBytes(of: UInt16(truncatingIfNeeded: value), toByteOffset: offset, as: UInt16.self)
                    offset &+= 2
                }
            } else if format == AudioStreamPCMFormat.int32.rawValue {
                var offset = 0
                while offset < byteCount & ~3 {
                    // Safety: offset + 4 <= byteCount (the loop bound), so the 4 bytes are inside the buffer.
                    let bits = unsafe data.loadUnaligned(fromByteOffset: offset, as: UInt32.self)
                    let value = fcvtzsInt32(Float(Int(truncatingIfNeeded: Int32(bitPattern: bits))) * gain)
                    // Safety: see above.
                    unsafe data.storeBytes(of: UInt32(truncatingIfNeeded: value), toByteOffset: offset, as: UInt32.self)
                    offset &+= 4
                }
            }
        }
        index &+= 1
    }
}

// A Float32 converted to Int32 as arm64's FCVTZS does: NaN gives 0, values out of range saturate.
@inline(__always)
private func fcvtzsInt32(_ value: Float) -> Int32 {
    if value != value {
        return 0
    }
    if value >= 2_147_483_648.0 {
        return 2_147_483_647
    }
    if value <= -2_147_483_648.0 {
        return -2_147_483_648
    }
    return Int32(value)
}

// UserMediaCaptureManagerProxy's source proxy's audioSamplesAvailable(): stores the quantum into the ring and signals the
// semaphore for each chunk of frames the web process can read. Its first stored quantum is an event for the main thread,
// which sends the web process the ring and the quantum's time.
private func feedProducer(
    _ state: UnsafeMutablePointer<OutputRenderState>,
    _ sink: UnsafeMutablePointer<CaptureSinkState>,
    _ list: UnsafeMutablePointer<AudioBufferList>,
    _ frameCount: UInt32,
    _ times: WebCore.AudioCaptureTimes
) {
    // Safety: only copies the two format structs, which hold no pointers.
    if !formatsMatch(unsafe sink.pointee.format, unsafe state.pointee.microphoneFormat) {
        // Safety: sink is live, as the snapshot keeps it, and this only accesses an atomic.
        _ = unsafe sink.pointee.droppedQuantumCount.add(1, ordering: .relaxed)
        return
    }
    // Safety: sink is live, as the snapshot keeps it, and this only accesses an atomic.
    if unsafe sink.pointee.isFeeding.exchange(true, ordering: .acquiring) {
        return
    }
    // Safety: sink is live as above, and this callback holds isFeeding, so it alone writes the ring.
    unsafe storeIntoProducerRing(state, sink, list, frameCount, times)
    // Safety: only releases isFeeding, which this callback holds.
    unsafe sink.pointee.isFeeding.store(false, ordering: .releasing)
}

private func storeIntoProducerRing(
    _ state: UnsafeMutablePointer<OutputRenderState>,
    _ sink: UnsafeMutablePointer<CaptureSinkState>,
    _ list: UnsafeMutablePointer<AudioBufferList>,
    _ frameCount: UInt32,
    _ times: WebCore.AudioCaptureTimes
) {
    // Safety: this callback holds isFeeding, so the main thread does not change the ring.
    let ring = unsafe sink.pointee.ring
    // Safety: only reads the header pointer.
    guard let header = unsafe ring.header else {
        return
    }
    // Safety: only reads or writes fields of the sink that this callback owns while it holds isFeeding.
    if !(unsafe sink.pointee.hasStarted) {
        // Safety: see above.
        unsafe sink.pointee.hasStarted = true
        // Safety: see above.
        unsafe sink.pointee.writeOffset = 0
        // Safety: see above.
        unsafe sink.pointee.remainingFrameCount = 0
        // Safety: see above.
        unsafe sink.pointee.startTimeValue = times.mediaTimeValue
        // Safety: see above.
        unsafe sink.pointee.startTimeScale = times.mediaTimeScale
        // Safety: only stores an atomic.
        unsafe sink.pointee.startTimeIsSet.store(true, ordering: .releasing)
        // Safety: state is live, and posting an event is wait-free.
        unsafe postEvent(state, AudioUnitEvent.sinkStarted)
    }
    // Safety: header was checked when the ring was attached, and the ring's owner keeps its writable memory.
    var headerView = unsafe IORingHeader(UnsafeMutableRawPointer(mutating: header))
    // Safety: the attachment check made the channels cover channelsByteCount bytes of that writable memory.
    var channels = unsafe IOBytes(UnsafeMutableRawPointer(mutating: ring.channels), Int(ring.channelsByteCount))
    // Safety: list is the live microphone list, laid out as CoreAudio does, with mNumberBuffers buffers.
    let sources = unsafe IOSourceBuffers(
        UnsafeRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self),
        Int(list.pointee.mNumberBuffers)
    )
    // Safety: only reads or writes fields of the sink that this callback owns while it holds isFeeding.
    let writeOffset = unsafe sink.pointee.writeOffset
    // Safety: the views cover the checked ring and the list, and this callback holds isFeeding, so it alone writes.
    _ = unsafe storeRingQuantum(ring.geometry, &headerView, &channels, &sink.pointee.storeBounds, sources, UInt64(frameCount), writeOffset)
    // Safety: only reads or writes fields of the sink that this callback owns while it holds isFeeding.
    unsafe sink.pointee.writeOffset = writeOffset &+ UInt64(frameCount)
    // Safety: see above.
    let framesToSend = UInt64(frameCount) &+ (unsafe sink.pointee.remainingFrameCount)
    // Safety: only reads a field of the attachment.
    let frameChunkSize = unsafe ring.frameChunkSize
    var signalCount = framesToSend / frameChunkSize
    // Safety: only reads or writes fields of the sink that this callback owns while it holds isFeeding.
    unsafe sink.pointee.remainingFrameCount = framesToSend &- signalCount &* frameChunkSize
    // Safety: only reads a field of the attachment.
    let semaphore = unsafe ring.semaphore
    while signalCount > 0 {
        _ = semaphore_signal(semaphore)
        signalCount &-= 1
    }
}

// CapturePreviewManager::audioSamplesAvailable(): the largest magnitude of the quantum's samples, read as Float32 as the C++
// read them, NaNs aside, kept until the main thread takes it.
private func feedPeak(
    _ state: UnsafeMutablePointer<OutputRenderState>,
    _ sink: UnsafeMutablePointer<CaptureSinkState>,
    _ list: UnsafeMutablePointer<AudioBufferList>
) {
    // Safety: only reads the microphone format of the live state.
    if unsafe state.pointee.microphoneFormat.mFormatFlags & kAudioFormatFlagIsFloat == 0 {
        return
    }
    // Safety: the buffers follow the 8-byte header of the live list, as CoreAudio lays it out.
    let buffers = unsafe UnsafeMutableRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
    var peak: UInt32 = 0
    var index = 0
    // Safety: reads mNumberBuffers of the live list.
    while index < Int(unsafe list.pointee.mNumberBuffers) {
        // Safety: index < mNumberBuffers, so the AudioBuffer is inside the list.
        let buffer = unsafe buffers.advanced(by: index).pointee
        // Safety: only reads a field of the AudioBuffer inside the list.
        if let data = unsafe buffer.mData {
            // Safety: see above.
            let count = Int(unsafe buffer.mDataByteSize) / 4
            var sample = 0
            while sample < count {
                // A magnitude's bits order as the magnitude does; those above infinity's are NaNs, which std::max() ignored.
                let magnitude = unsafe data.loadUnaligned(fromByteOffset: sample &* 4, as: UInt32.self) & 0x7FFF_FFFF
                if magnitude <= 0x7F80_0000 && magnitude > peak {
                    peak = magnitude
                }
                sample &+= 1
            }
        }
        index &+= 1
    }
    // Safety: sink is live, as the snapshot keeps it, and this only accesses an atomic.
    var current = unsafe sink.pointee.peakBits.load(ordering: .relaxed)
    while peak > current {
        // Safety: sink is live, as the snapshot keeps it, and this only accesses an atomic.
        let (exchanged, original) = unsafe sink.pointee.peakBits.compareExchange(expected: current, desired: peak, ordering: .relaxed)
        if exchanged {
            break
        }
        current = original
    }
}

// The times of a microphone quantum, with the C++'s conversions as compiled for arm64 (saturating): its sample time
// truncated to an integer frame, the host time scaled to the presentation clock, and the times its sample buffer records.
private func audioCaptureTimes(_ sampleTime: Float64, _ hostTime: UInt64, _ dtsConversionRatio: Float64, _ sampleRate: Float64)
    -> WebCore.AudioCaptureTimes
{
    var times = WebCore.AudioCaptureTimes()
    let adjustedHostTime = dtsConversionRatio * float64(hostTime)
    let frame = saturatingUInt64(sampleTime)
    times.sampleTime = sampleTime
    times.mediaTimeValue = Int64(bitPattern: frame)
    let scale = saturatingUInt64(sampleRate)
    times.mediaTimeScale = scale > 0xFFFF_FFFF ? 0xFFFF_FFFF : UInt32(truncatingIfNeeded: scale)
    times.adjustedHostTime = adjustedHostTime
    times.bufferTimestamp = saturatingUInt64(adjustedHostTime)
    times.bufferHostTime = float64(frame)
    return times
}

// A double converted to uint64_t as arm64's fcvtzu does: NaN and negative values give 0, values too large give the maximum.
@inline(__always)
private func saturatingUInt64(_ value: Float64) -> UInt64 {
    if value >= 18_446_744_073_709_551_616.0 {
        return UInt64.max
    }
    return value > 0 ? UInt64(value) : 0
}

// The capture unit's speaker callback (CoreAudioCaptureUnit::provideSpeakerData()): takes the speaker snapshot the main
// thread published, then plays out its track Swift to Swift, or outputs silence while the unit reconfigures, until the main
// thread has told the speaker's producer that the unit started, or without a track.
func speakerRenderCallback(
    _ refCon: UnsafeMutableRawPointer,
    _ actionFlags: UnsafeMutablePointer<UInt32>,
    _ timeStamp: UnsafePointer<AudioTimeStamp>,
    _ busNumber: UInt32,
    _ frameCount: UInt32,
    _ ioData: UnsafeMutablePointer<AudioBufferList>?
) -> OSStatus {
    precondition(pthread_main_np() == 0)
    // Safety: refCon is the OutputRenderState that the unit installed, which stays live until the unit is disposed.
    let state = unsafe refCon.assumingMemoryBound(to: OutputRenderState.self)
    // Safety: state is live (refCon above), and this only accesses an atomic.
    precondition(!(unsafe state.pointee.isRendering.exchange(true, ordering: .acquiring)))
    // Safety: only unwraps ioData, which CoreAudio passes non-nil and live for the callback.
    guard let ioData = unsafe ioData else {
        preconditionFailure()
    }
    // Safety: IO thread only, which this callback is; takePublished uses the mailbox as its comment says.
    unsafe takePublished(&state.pointee.speakerMailbox)
    var track: UnsafeMutablePointer<TrackPlayoutState>? = nil
    // Safety: current is the IO thread's snapshot, which this callback uses until the next takePublished.
    if let snapshot = unsafe state.pointee.speakerMailbox.current {
        // Safety: current is a published CaptureSnapshot, live until the main thread frees it once retired.
        unsafe track = snapshot.assumingMemoryBound(to: CaptureSnapshot.self).pointee.speakerTrack
    }
    let status: OSStatus
    // Safety: only loads atomics of the live state.
    if let track = unsafe track, !(unsafe state.pointee.isReconfiguring.load(ordering: .acquiring)),
        // Safety: see above.
        !(unsafe state.pointee.speakerStartPending.load(ordering: .acquiring)),
        // Safety: see above.
        unsafe state.pointee.speakerStartAcknowledged.load(ordering: .acquiring)
    {
        // Safety: track is kept alive by the snapshot, and ioData is CoreAudio's list.
        status = unsafe renderTrack(track, ioData, frameCount, actionFlags)
    } else {
        // Safety: only exchanges an atomic of the live state.
        if unsafe state.pointee.speakerStartPending.exchange(false, ordering: .acquiringAndReleasing) {
            // Safety: state is live, and posting an event is wait-free.
            unsafe postEvent(state, AudioUnitEvent.speakerStarting)
        }
        // Safety: ioData is the AudioBufferList that CoreAudio passes the callback, live for it.
        var output = unsafe IOBufferList(ioData)
        // Safety: state is live, and speakerBytesPerFrame is only read.
        let speakerBytesPerFrame = unsafe state.pointee.speakerBytesPerFrame
        zeroTrackOutput(&output, UInt64(frameCount) &* speakerBytesPerFrame)
        // Safety: actionFlags is the pointer CoreAudio passes, live for the callback.
        unsafe actionFlags.pointee = silenceActionFlag
        status = 0
    }
    // Safety: only releases isRendering, which this callback holds.
    unsafe state.pointee.isRendering.store(false, ordering: .releasing)
    return status
}

// MARK: The mock capture unit

// MockAudioCaptureUnit::increaseBufferSize(): the mock's quanta fake a microphone buffer that is too small until a buffer
// is big enough (mockCaptureRender()).
let mockShouldIncreaseBufferSize = Atomic<Bool>(false)

// The mock microphone's buffers (AudioCaptureUnit.swift's MockCaptureBackend), at an address that stays put for the mock's
// life, which its render function copies into the microphone's, as MockAudioCaptureInternalUnit's did. The mock's queue
// allocates them before its first quantum.
@unsafe struct MockCaptureBuffers: ~Copyable {
    var list: UnsafeMutablePointer<AudioBufferList>? = nil
    var data: UnsafeMutableRawPointer? = nil
    var bytesPerBuffer: Int = 0
    var bytesPerPacket: UInt32 = 0
}

@safe struct MockCaptureBuffersReference: @unchecked Sendable {
    fileprivate let buffers: UnsafeMutablePointer<MockCaptureBuffers>
}

func makeMockCaptureBuffers() -> MockCaptureBuffersReference {
    let buffers = UnsafeMutablePointer<MockCaptureBuffers>.allocate(capacity: 1)
    // Safety: buffers was allocated above for one MockCaptureBuffers, uninitialized, so this is its first write.
    unsafe buffers.initialize(to: MockCaptureBuffers())
    // Safety: the reference owns the allocation, which freeMockCaptureBuffers() frees once.
    return unsafe MockCaptureBuffersReference(buffers: buffers)
}

// Once the mock's queue is done with them.
func freeMockCaptureBuffers(_ reference: MockCaptureBuffersReference) {
    reference.freeList()
    // Safety: the buffers are the allocation made by makeMockCaptureBuffers(), freed here once, after the mock's queue.
    unsafe reference.buffers.deinitialize(count: 1)
    // Safety: see above.
    unsafe reference.buffers.deallocate()
}

extension MockCaptureBuffersReference {
    var isAllocated: Bool {
        // Safety: only reads a field of the live buffers.
        unsafe buffers.pointee.list != nil
    }

    fileprivate func freeList() {
        // Safety: see above.
        if let list = unsafe buffers.pointee.list {
            // Safety: list was allocated by allocate(), freed once and cleared below.
            unsafe UnsafeMutableRawPointer(list).deallocate()
        }
        // Safety: data was allocated by allocate(), freed once and cleared below.
        unsafe buffers.pointee.data?.deallocate()
        // Safety: the mock's queue owns the buffers, as the comment above says.
        unsafe buffers.pointee.list = nil
        // Safety: see above.
        unsafe buffers.pointee.data = nil
    }

    // A WebAudioBufferList's buffers for frameCount frames of the format, zeroed.
    func allocate(_ format: AudioStreamBasicDescription, frameCount: Int) {
        freeList()
        let isInterleaved = format.mFormatFlags & kAudioFormatFlagIsNonInterleaved == 0
        let bufferCount = isInterleaved ? 1 : Int(format.mChannelsPerFrame)
        let channelsPerBuffer: UInt32 = isInterleaved ? format.mChannelsPerFrame : 1
        let sizes = webAudioBufferListSizes(channelsPerBuffer, format.mBytesPerFrame, UInt32(bufferCount), UInt64(frameCount))
        precondition(sizes.isValid && bufferCount > 0 && sizes.bytesPerBuffer <= UInt64(UInt32.max))
        let bytesPerBuffer = Int(sizes.bytesPerBuffer)
        // Safety: allocates room for the count and bufferCount AudioBuffers, freed by freeList().
        let list = unsafe UnsafeMutableRawPointer.allocate(byteCount: 8 &+ bufferCount &* MemoryLayout<AudioBuffer>.stride, alignment: 16)
            .assumingMemoryBound(to: AudioBufferList.self)
        // Safety: list was allocated above, and the count matches the buffers initialized below.
        unsafe list.pointee.mNumberBuffers = UInt32(bufferCount)
        let flatByteCount = Int(sizes.flatBufferSize)
        let data = UnsafeMutableRawPointer.allocate(byteCount: flatByteCount == 0 ? 1 : flatByteCount, alignment: 16)
        // Safety: data was allocated above with at least flatByteCount bytes.
        unsafe data.initializeMemory(as: UInt8.self, repeating: 0, count: flatByteCount)
        // Safety: the buffers follow the 8-byte header, in the room allocated above.
        let audioBuffers = unsafe UnsafeMutableRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
        var index = 0
        while index < bufferCount {
            // Safety: index < bufferCount, so the buffer is inside the list allocated above.
            unsafe audioBuffers.advanced(by: index).initialize(
                to: AudioBuffer(
                    mNumberChannels: channelsPerBuffer,
                    mDataByteSize: UInt32(bytesPerBuffer),
                    mData: data.advanced(by: index &* bytesPerBuffer)
                )
            )
            index &+= 1
        }
        // Safety: the mock's queue owns the buffers, as the comment above says.
        unsafe buffers.pointee.list = list
        // Safety: see above.
        unsafe buffers.pointee.data = data
        // Safety: see above.
        unsafe buffers.pointee.bytesPerBuffer = bytesPerBuffer
        // Safety: see above.
        unsafe buffers.pointee.bytesPerPacket = format.mBytesPerPacket
    }

    // MockAudioCaptureInternalUnit::generateSampleBuffers(): each buffer holds byteCount bytes, the first count Float32
    // samples of which are samples from start plus a hum of humPeriod frames from frame humStart, as addHum() made it.
    func fill(byteCount: UInt32, _ samples: borrowing [Float], start: Int, count: Int, humStart: UInt64, humPeriod: Float) {
        // Safety: only reads the list pointer, which the guard checks.
        guard let list = unsafe buffers.pointee.list else {
            preconditionFailure()
        }
        // Safety: only reads a field of the live buffers.
        let bytesPerBuffer = unsafe buffers.pointee.bytesPerBuffer
        precondition(Int(byteCount) <= bytesPerBuffer && count >= 0 && count &* 4 <= Int(byteCount))
        precondition(start >= 0 && count <= samples.count &- start)
        // Safety: the buffers follow the 8-byte header of the live list, as CoreAudio lays it out.
        let audioBuffers = unsafe UnsafeMutableRawPointer(list).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
        let tau = 2 * Double.pi
        var index = 0
        // Safety: reads mNumberBuffers of the live list.
        while index < Int(unsafe list.pointee.mNumberBuffers) {
            // Safety: index < mNumberBuffers, so the AudioBuffer is inside the list.
            let buffer = unsafe audioBuffers.advanced(by: index)
            // Safety: byteCount <= bytesPerBuffer (checked above), the size each buffer was allocated with.
            unsafe buffer.pointee.mDataByteSize = byteCount
            // Safety: mData is the buffer's allocation of bytesPerBuffer bytes, which the guard checks is non-nil.
            guard let floats = unsafe buffer.pointee.mData?.assumingMemoryBound(to: Float.self) else {
                preconditionFailure()
            }
            var frame = 0
            while frame < count {
                let hum = Float(Double(Float(0.1)) * sin(Double(humStart &+ UInt64(frame)) * tau / Double(humPeriod)))
                // Safety: frame < count and count * 4 <= bytesPerBuffer (checked above), so the float is inside.
                unsafe floats[frame] = samples[start &+ frame] + hum
                frame &+= 1
            }
            index &+= 1
        }
    }
}

// The microphone callback of a mock capture unit renders the mock's buffers with mockCaptureRender().
func attachMockCaptureRender(_ state: RenderStateReference, _ buffers: MockCaptureBuffersReference) {
    // Safety: buffers.buffers is the mock's allocation, live for the mock's life, as the comment above says.
    unsafe state.setCaptureRender(mockCaptureRender, target: UnsafeMutableRawPointer(buffers.buffers))
}

// MockAudioCaptureInternalUnit::render(): copies frameCount packets of each mock buffer into the destination, or fails as
// the C++ did when asked to fake a too-small buffer.
private func mockCaptureRender(
    _ target: UnsafeMutableRawPointer,
    _ actionFlags: UnsafeMutablePointer<UInt32>?,
    _ timeStamp: UnsafePointer<AudioTimeStamp>,
    _ busNumber: UInt32,
    _ frameCount: UInt32,
    _ destination: UnsafeMutablePointer<AudioBufferList>
) -> OSStatus {
    // Safety: target is the MockCaptureBuffers that attachMockCaptureRender installed, live for the mock's life.
    let mock = unsafe target.assumingMemoryBound(to: MockCaptureBuffers.self)
    // Safety: destination is the capture unit's live microphone list.
    let destinationCount = Int(unsafe destination.pointee.mNumberBuffers)
    // Safety: the buffers follow the 8-byte header of the live list, as CoreAudio lays it out.
    let destinationBuffers = unsafe UnsafeMutableRawPointer(destination).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
    // Safety: only reads a field of the live buffers.
    let copySize = Int(frameCount) &* Int(unsafe mock.pointee.bytesPerPacket)
    if mockShouldIncreaseBufferSize.load(ordering: .relaxed) {
        // Safety: only reads a field of the first destination buffer, after the count check.
        if destinationCount != 0 && copySize <= Int(unsafe destinationBuffers.pointee.mDataByteSize) {
            mockShouldIncreaseBufferSize.store(false, ordering: .relaxed)
        }
        // Still an error: there isn't enough data to write.
        return -50
    }
    // Safety: only reads the list pointer, which the guard checks.
    guard let source = unsafe mock.pointee.list else {
        preconditionFailure()
    }
    // Safety: reads mNumberBuffers of the mock's live list.
    let sourceCount = Int(unsafe source.pointee.mNumberBuffers)
    if destinationCount > sourceCount {
        return -50
    }
    // Safety: the buffers follow the 8-byte header of the live list, as CoreAudio lays it out.
    let sourceBuffers = unsafe UnsafeMutableRawPointer(source).advanced(by: 8).assumingMemoryBound(to: AudioBuffer.self)
    var index = 0
    while index < destinationCount {
        // Safety: index < destinationCount <= sourceCount, so both buffers are inside their lists.
        let from = unsafe sourceBuffers.advanced(by: index).pointee
        // Safety: see above.
        let to = unsafe destinationBuffers.advanced(by: index).pointee
        // Safety: see above.
        precondition(copySize <= Int(unsafe from.mDataByteSize))
        // Safety: see above.
        if copySize > Int(unsafe to.mDataByteSize) {
            return -50
        }
        if copySize != 0 {
            // Safety: only unwraps the data pointers of buffers inside their lists.
            guard let toData = unsafe to.mData, let fromData = unsafe from.mData else {
                preconditionFailure()
            }
            // Safety: copySize <= both buffers' mDataByteSize (checked above), and the two do not overlap.
            _ = unsafe memmove(toData, fromData, copySize)
        }
        index &+= 1
    }
    return 0
}

// MockAudioCaptureInternalUnit::emitSampleBuffers(): calls a capture unit's microphone callback for exposedFrameCount
// frames, then its speaker callback for frameCount frames into the mock's buffers, as its IO thread would.
func emitMockQuantum(
    _ state: RenderStateReference,
    _ buffers: MockCaptureBuffersReference,
    sampleTime: Float64,
    frameCount: UInt32,
    exposedFrameCount: UInt32
) {
    // Safety: only reads the list pointer, which the guard checks.
    guard let list = unsafe buffers.buffers.pointee.list else {
        preconditionFailure()
    }
    var timeStamp = AudioTimeStamp()
    timeStamp.mSampleTime = sampleTime
    timeStamp.mHostTime = saturatingUInt64(sampleTime)
    var flags: UInt32 = 0
    // Safety: state is the unit's live state, and flags and timeStamp are live locals.
    _ = unsafe microphoneRenderCallback(state.refCon, &flags, &timeStamp, 1, exposedFrameCount, nil)
    flags = 0
    // Safety: as above, and list is the mock's live list.
    _ = unsafe speakerRenderCallback(state.refCon, &flags, &timeStamp, 1, frameCount, list)
}


// MARK: Tests

// Tests only, on a thread other than the main thread and while the main thread leaves the unit alone: renders one quantum
// of frameCount frames into ioData, by calling the unit's render callback (a capture unit's speaker callback) directly, or
// through AudioUnitRender() on a unit made for testing.
@_expose(Cxx)
func audioOutputUnitRenderForTesting(
    _ identifier: UInt64,
    _ ioData: UnsafeMutablePointer<AudioBufferList>,
    _ frameCount: UInt32,
    _ sampleTime: Float64,
    _ throughAudioUnit: Bool,
    _ actionFlags: UnsafeMutablePointer<UInt32>
) -> Int32 {
    // Safety: tests only, and the main thread leaves the unit tables alone during the call, as the comment above says.
    if let unit = unsafe captureUnits[identifier] {
        precondition(!throughAudioUnit)
        var timeStamp = AudioTimeStamp()
        timeStamp.mSampleTime = sampleTime
        timeStamp.mFlags = .sampleTimeValid
        // Safety: renderState.refCon is the unit's live render state, and timeStamp and actionFlags are live.
        return unsafe speakerRenderCallback(unit.renderState.refCon, actionFlags, &timeStamp, 0, frameCount, ioData)
    }
    // Safety: see above.
    guard let unit = unsafe outputUnits[identifier] else {
        return kAudio_ParamError
    }
    // Safety: ioData and actionFlags are live pointers from the caller, and the unit stays alive as above.
    return unsafe unit.renderForTesting(ioData, frameCount, sampleTime, throughAudioUnit, actionFlags)
}

#endif // ENABLE_WEBCORE_SWIFT
