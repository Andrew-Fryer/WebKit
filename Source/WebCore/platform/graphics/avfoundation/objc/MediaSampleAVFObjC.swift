// Copyright (C) 2016-2021 Apple Inc. All rights reserved.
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

import CoreMedia
internal import Foundation
import WebCore_Private.Core.CMParsingTypes
import WebCore_Private.Core.CMUtilities
import WebCore_Private.Core.MediaSampleAVFObjC
import WebCore_Private.Core.MediaSourceSwiftTypes

// MediaSampleAVFObjC's members, and the sample walks of CMUtilities.mm that only they call. platformSample() stays in
// C++: a PlatformSample holds a Variant of a RetainPtr, which Swift cannot build.

extension WebCore.MediaSampleAVFObjC {
    // Every member reads the sample buffer the constructor was given.
    private var sample: CMSampleBuffer {
        // m_sample holds the buffer for as long as this object does, and the read retains it for the caller.
        unsafe sampleBuffer().takeUnretainedValue()
    }

    @cxx
    @implementation
    func commonInit() {
        let sample = self.sample
        var presentationTime = CMSampleBufferGetOutputPresentationTimeStamp(sample)
        if !presentationTime.hasValidFlag {
            presentationTime = CMSampleBufferGetPresentationTimeStamp(sample)
        }
        m_presentationTime = toMediaTime(presentationTime)

        let decodeTime = CMSampleBufferGetDecodeTimeStamp(sample)
        m_decodeTime = decodeTime.hasValidFlag ? toMediaTime(decodeTime) : m_presentationTime

        var duration = CMSampleBufferGetOutputDuration(sample)
        if !duration.hasValidFlag {
            duration = CMSampleBufferGetDuration(sample)
        }
        m_duration = toMediaTime(duration)

        #if ENABLE_ENCRYPTED_MEDIA && HAVE_AVCONTENTKEYSESSION
        m_keyIDs = WebCore.getKeyIDs(CMSampleBufferGetFormatDescription(sample))
        #endif
    }

    // HasSyncInfo, IsSync and IsNonDisplaying from one read of the attachments array: an array is the sync
    // information, the first sample's NotSync decides IsSync, and any sample's DoNotDisplay sets IsNonDisplaying.
    // flags() adds IsProtected from the key IDs.
    @cxx
    @implementation
    static func sampleBufferFlags(_ sample: CMSampleBuffer?) -> WebCore.MediaSample.SampleFlags {
        guard let sample, let attachments = attachmentsArray(sample, createIfNecessary: false) else {
            return WebCore.MediaSample.IsSync
        }
        let count = CFArrayGetCount(attachments)
        guard count > 0 else {
            return WebCore.MediaSample.SampleFlags(rawValue: WebCore.MediaSample.HasSyncInfo.rawValue | WebCore.MediaSample.IsSync.rawValue)
        }
        var flags = WebCore.MediaSample.HasSyncInfo.rawValue
        let first = attachmentDictionary(attachments, 0)
        if isAttachmentRandomAccess(first) {
            flags |= WebCore.MediaSample.IsSync.rawValue
        }
        if isAttachmentNonDisplaying(first) {
            return WebCore.MediaSample.SampleFlags(rawValue: flags | WebCore.MediaSample.IsNonDisplaying.rawValue)
        }
        for index in 1..<count where isAttachmentNonDisplaying(attachmentDictionary(attachments, index)) {
            return WebCore.MediaSample.SampleFlags(rawValue: flags | WebCore.MediaSample.IsNonDisplaying.rawValue)
        }
        return WebCore.MediaSample.SampleFlags(rawValue: flags)
    }

    @cxx
    @implementation
    override func presentationSize() -> WebCore.FloatSize {
        guard let formatDescription = CMSampleBufferGetFormatDescription(sample),
            CMFormatDescriptionGetMediaType(formatDescription) == kCMMediaType_Video
        else {
            return WebCore.FloatSize()
        }
        return WebCore.FloatSize(
            CMVideoFormatDescriptionGetPresentationDimensions(formatDescription, usePixelAspectRatio: true, useCleanAperture: true)
        )
    }

    @cxx
    @implementation
    override func offsetTimestampsBy(_ offset: WTF.MediaTime) {
        let sample = self.sample
        guard var timings = copyTimingInfos(sample) else {
            return
        }
        if case .one(var timing) = timings {
            offsetTiming(&timing, by: offset)
            timings = .one(timing)
        } else {
            timings.updateEach { offsetTiming(&$0, by: offset) }
        }
        guard let newSample = copyWithNewTiming(sample, timings) else {
            return
        }
        m_presentationTime = m_presentationTime + offset
        m_decodeTime = m_decodeTime + offset
        setSampleBuffer(newSample)
    }

    @cxx
    @implementation
    override func setTimestamps(_ presentationTimestamp: WTF.MediaTime, _ decodeTimestamp: WTF.MediaTime) {
        let sample = self.sample
        guard var timings = copyTimingInfos(sample) else {
            return
        }
        if case .one(var timing) = timings {
            setTiming(&timing, presentationTimestamp, decodeTimestamp)
            timings = .one(timing)
        } else {
            timings.updateEach { setTiming(&$0, presentationTimestamp, decodeTimestamp) }
        }
        guard let newSample = copyWithNewTiming(sample, timings) else {
            return
        }
        m_presentationTime = presentationTimestamp
        m_decodeTime = decodeTimestamp
        setSampleBuffer(newSample)
    }

    @cxx
    @implementation
    public override func isDivisable() -> Bool {
        CMSampleBufferGetNumSamples(sample) > 1
    }

    @cxx
    @implementation
    func divide() -> WebCore.MediaSampleAVFObjCVector {
        let sample = self.sample
        let numSamples = CMSampleBufferGetNumSamples(sample)
        var samples = WebCore.MediaSampleAVFObjCVector()
        if numSamples == 1 {
            samples.append(consuming: .init(self))
            return samples
        }
        samples.reserveCapacity(numSamples)
        let id = m_id
        let status = forEachSample(sample) { subSample, _ in
            samples.append(consuming: WebCore.MediaSampleAVFObjC.create(subSample, id))
            return noErr
        }
        return status == noErr ? samples : WebCore.MediaSampleAVFObjCVector()
    }

    @cxx
    @implementation
    public override func divide(
        _ presentationTime: WTF.MediaTime,
        _ useEndTime: WebCore.MediaSample.UseEndTime
    ) -> WebCore.MediaSampleRefPtrPair {
        var result = WebCore.MediaSampleRefPtrPair(first: .init(), second: .init())
        let sample = self.sample
        guard CMSampleBufferGetNumSamples(sample) > 1 else {
            return result
        }

        var samplesBeforePresentationTime = 0
        let status = forEachSample(sample) { subSample, _ in
            var timeStamp = CMSampleBufferGetOutputPresentationTimeStamp(subSample)
            if !timeStamp.isValid {
                timeStamp = CMSampleBufferGetPresentationTimeStamp(subSample)
            }

            if useEndTime == .Use {
                var duration = CMSampleBufferGetOutputDuration(subSample)
                if !duration.isValid {
                    duration = CMSampleBufferGetDuration(subSample)
                }
                // MediaTime's ordering is partial: an invalid operand against a valid one is unordered, and both > and
                // >= are false then.
                if presentationTime.isLess(than: toMediaTime(CMTimeAdd(timeStamp, duration))) {
                    return 1
                }
            } else {
                let time = toMediaTime(timeStamp)
                if time.isGreaterOrEqual(to: presentationTime) {
                    return 1
                }
            }
            samplesBeforePresentationTime += 1
            return noErr
        }
        if status == kCMSampleBufferError_CannotSubdivide {
            return result
        }

        if samplesBeforePresentationTime == 0 {
            let base: WebCore.MediaSample = self
            result.second = .init(base)
            return result
        }

        let sampleCount = CMSampleBufferGetNumSamples(sample)
        if samplesBeforePresentationTime >= sampleCount {
            let base: WebCore.MediaSample = self
            result.first = .init(base)
            return result
        }

        guard
            let sampleBefore = copySampleBufferForRange(sample, CFRange(location: 0, length: samplesBeforePresentationTime)),
            let sampleAfter = copySampleBufferForRange(
                sample,
                CFRange(location: samplesBeforePresentationTime, length: sampleCount - samplesBeforePresentationTime)
            )
        else {
            return result
        }

        let before = WebCore.MediaSampleAVFObjC.create(sampleBefore, m_id)
        let after = WebCore.MediaSampleAVFObjC.create(sampleAfter, m_id)
        let beforeBase: WebCore.MediaSample = before.get()
        let afterBase: WebCore.MediaSample = after.get()
        result.first = .init(beforeBase)
        result.second = .init(afterBase)
        return result
    }

    @cxx
    @implementation
    public override func createNonDisplayingCopy() -> WebCore.MediaSampleRef {
        let sample = self.sample
        let newSample = copyOfSampleBuffer(sample)
        assert(newSample != nil)

        let isAudio = CMSampleBufferGetFormatDescription(sample).map { CMFormatDescriptionGetMediaType($0) == kCMMediaType_Audio } ?? false
        let attachmentKey =
            isAudio
            ? CoreMediaSoftLink.kCMSampleBufferAttachmentKey_TrimDurationAtStart : CoreMediaSoftLink.kCMSampleAttachmentKey_DoNotDisplay

        let attachments = newSample.flatMap { attachmentsArray($0, createIfNecessary: true) }
        assert(attachments != nil)
        if let attachments {
            for index in 0..<CFArrayGetCount(attachments) {
                mutableAttachmentDictionary(attachments, index).setObject(NSNumber(value: true), forKey: attachmentKey as NSString)
            }
        }

        let copy = WebCore.MediaSampleAVFObjC.create(newSample, m_id)
        return WebCore.MediaSampleRef(copy.get())
    }

    @cxx
    @implementation
    override func createCopyWithAdjustedStartTime(_ offset: WTF.MediaTime) -> WebCore.MediaSampleRef {
        let sample = self.sample
        let clampedOffset = WTF.MediaTime.maximum(.zero, .minimum(offset, m_duration))

        guard var timings = copyTimingInfos(sample), !timings.isEmpty else {
            return WebCore.MediaSampleRef(self)
        }

        let cmOffset = clampedOffset.cmTime

        if case .one(var timing) = timings {
            advanceTiming(&timing, by: cmOffset)
            timings = .one(timing)
        } else {
            timings.updateEach { advanceTiming(&$0, by: cmOffset) }
        }

        guard let newSample = copyWithNewTiming(sample, timings) else {
            return WebCore.MediaSampleRef(self)
        }
        let copy = WebCore.MediaSampleAVFObjC.create(newSample, m_id)
        return WebCore.MediaSampleRef(copy.get())
    }

    @cxx
    @implementation
    func isHomogeneous() -> Bool {
        guard let attachments = attachmentsArray(sample, createIfNecessary: true) else {
            return true
        }
        let count = CFArrayGetCount(attachments)
        guard count > 1 else {
            return true
        }
        let first = attachmentDictionary(attachments, 0)
        let isSync = isAttachmentRandomAccessAsAnyValue(first)
        let isNonDisplaying = isAttachmentNonDisplaying(first)
        for index in 1..<count {
            let attachment = attachmentDictionary(attachments, index)
            if isSync != isAttachmentRandomAccessAsAnyValue(attachment) || isNonDisplaying != isAttachmentNonDisplaying(attachment) {
                return false
            }
        }
        return true
    }

    @cxx
    @implementation
    func divideIntoHomogeneousSamples() -> WebCore.MediaSampleAVFObjCVector {
        let sample = self.sample
        var samples = WebCore.MediaSampleAVFObjCVector()
        guard let attachments = attachmentsArray(sample, createIfNecessary: true), CFArrayGetCount(attachments) > 1 else {
            samples.append(consuming: .init(self))
            return samples
        }

        let count = CFArrayGetCount(attachments)
        let first = attachmentDictionary(attachments, 0)
        let isSync = isAttachmentRandomAccessAsAnyValue(first)
        let isNonDisplaying = isAttachmentNonDisplaying(first)
        var ranges: [CFRange] = []
        var currentRangeStart = 0
        var currentRangeLength = 1
        for index in 1..<count {
            defer { currentRangeLength += 1 }
            let attachment = attachmentDictionary(attachments, index)
            if isSync == isAttachmentRandomAccessAsAnyValue(attachment) && isNonDisplaying == isAttachmentNonDisplaying(attachment) {
                continue
            }
            ranges.append(CFRange(location: currentRangeStart, length: currentRangeLength))
            currentRangeStart = index
            currentRangeLength = 0
        }
        ranges.append(CFRange(location: currentRangeStart, length: currentRangeLength))

        if ranges.count == 1 {
            samples.append(consuming: .init(self))
            return samples
        }

        samples.reserveCapacity(ranges.count)
        for range in ranges {
            guard let subSample = copySampleBufferForRange(sample, range) else {
                return WebCore.MediaSampleAVFObjCVector()
            }
            samples.append(consuming: WebCore.MediaSampleAVFObjC.create(subSample, m_id))
        }
        return samples
    }
}

// MARK: Attachments

// A sample buffer's attachments, one dictionary per sample. The array is read in place, one element at a time: converting it to a
// Swift array would copy the CoreMedia array and check every element on each call.
private func attachmentsArray(_ sample: CMSampleBuffer, createIfNecessary: Bool) -> CFArray? {
    CMSampleBufferGetSampleAttachmentsArray(sample, createIfNecessary: createIfNecessary)
}

// The element is checked by its CoreFoundation type: reading it through NSArray gives an Any and a dynamic cast.
private func attachmentDictionary(_ attachments: CFArray, _ index: Int) -> NSDictionary {
    guard let dictionary = WebCore.sampleAttachmentsDictionary(attachments, index) else {
        preconditionFailure("A sample attachments array holds only dictionaries")
    }
    return dictionary as NSDictionary
}

private func mutableAttachmentDictionary(_ attachments: CFArray, _ index: Int) -> NSMutableDictionary {
    guard let dictionary = attachmentDictionary(attachments, index) as? NSMutableDictionary else {
        preconditionFailure("A sample attachments array holds only mutable dictionaries")
    }
    return dictionary
}

// A sample is random access unless it says it is not sync. flags() reads only a CFBoolean, as isCMSampleBufferRandomAccess() does,
// and a CFBoolean is true only as kCFBooleanTrue, so the value is compared by identity: any other value leaves the sample random access.
private func isAttachmentRandomAccess(_ attachments: NSDictionary) -> Bool {
    guard let notSync = attachments.object(forKey: CoreMediaSoftLink.kCMSampleAttachmentKey_NotSync) else {
        return true
    }
    return (notSync as AnyObject) !== kCFBooleanTrue
}

// isHomogeneous() and divideIntoHomogeneousSamples() read NotSync as CFBooleanGetValue() does, without checking its type: that
// sends any value but a CFBoolean boolValue, so a number or a string that is true makes the sample not sync, and a value without
// boolValue stops the process.
private func isAttachmentRandomAccessAsAnyValue(_ attachments: NSDictionary) -> Bool {
    guard let notSync = attachments.object(forKey: CoreMediaSoftLink.kCMSampleAttachmentKey_NotSync) else {
        return true
    }
    let value = notSync as AnyObject
    if value === kCFBooleanTrue {
        return false
    }
    if value === kCFBooleanFalse {
        return true
    }
    if let number = value as? NSNumber {
        return !number.boolValue
    }
    if let string = value as? NSString {
        return !string.boolValue
    }
    preconditionFailure("A sample's NotSync attachment has no boolValue")
}

private func isAttachmentNonDisplaying(_ attachments: NSDictionary) -> Bool {
    attachments.object(forKey: CoreMediaSoftLink.kCMSampleAttachmentKey_DoNotDisplay) != nil
}

// MARK: Timing

// The timings of a sample buffer. A buffer nearly always has one entry, which is held in the value: reading it makes no heap
// allocation. Any other count is an array, empty for a buffer with none.
private enum SampleTimings {
    case one(CMSampleTimingInfo)
    case many([CMSampleTimingInfo])

    var isEmpty: Bool {
        if case .many(let timings) = self {
            return timings.isEmpty
        }
        return false
    }

    // Applies body to each entry of an array, in order. The one-entry case is edited where it is read, in line.
    @inline(never)
    mutating func updateEach(_ body: (inout CMSampleTimingInfo) -> Void) {
        guard case .many(var timings) = self else {
            return
        }
        // Drops this value's reference to the array first, so the array is uniquely held and the writes do not copy it.
        self = .one(CMSampleTimingInfo())
        for index in timings.indices {
            body(&timings[index])
        }
        self = .many(timings)
    }
}

// CMTime.isValid, read from the flags in line: CMTIME_IS_VALID, as the C++ reads it.
extension CMTime {
    @inline(always)
    fileprivate var hasValidFlag: Bool {
        flags.contains(.valid)
    }
}

// The edits of a timing entry, for one entry and for each entry of an array.
@inline(always)
private func offsetTiming(_ timing: inout CMSampleTimingInfo, by offset: WTF.MediaTime) {
    timing.presentationTimeStamp = (toMediaTime(timing.presentationTimeStamp) + offset).cmTime
    timing.decodeTimeStamp = (toMediaTime(timing.decodeTimeStamp) + offset).cmTime
}

@inline(always)
private func setTiming(_ timing: inout CMSampleTimingInfo, _ presentationTimestamp: WTF.MediaTime, _ decodeTimestamp: WTF.MediaTime) {
    timing.presentationTimeStamp = presentationTimestamp.cmTime
    timing.decodeTimeStamp = decodeTimestamp.cmTime
}

@inline(always)
private func advanceTiming(_ timing: inout CMSampleTimingInfo, by cmOffset: CMTime) {
    if timing.presentationTimeStamp.hasValidFlag {
        timing.presentationTimeStamp = CMTimeAdd(timing.presentationTimeStamp, cmOffset)
    }
    if timing.decodeTimeStamp.hasValidFlag {
        timing.decodeTimeStamp = CMTimeAdd(timing.decodeTimeStamp, cmOffset)
    }
    if timing.duration.hasValidFlag {
        var newDuration = CMTimeSubtract(timing.duration, cmOffset)
        if CMTimeCompare(newDuration, CoreMediaSoftLink.kCMTimeZero) < 0 {
            newDuration = CoreMediaSoftLink.kCMTimeZero
        }
        timing.duration = newDuration
    }
}

// The callee writes the entry count to the out-parameter, a local, then fills count entries of the buffer it is given: the local
// entry for a count of 1, else an array of that length.
private func copyTimingInfos(_ sample: CMSampleBuffer) -> SampleTimings? {
    var count: CMItemCount = 0
    guard unsafe CMSampleBufferGetSampleTimingInfoArray(sample, entryCount: 0, arrayToFill: nil, entriesNeededOut: &count) == noErr else {
        return nil
    }
    if count == 1 {
        var timing = CMSampleTimingInfo()
        guard unsafe CMSampleBufferGetSampleTimingInfoArray(sample, entryCount: 1, arrayToFill: &timing, entriesNeededOut: nil) == noErr
        else {
            return nil
        }
        return .one(timing)
    }
    return copyTimingInfosArray(sample, count)
}

// The array read, for a count other than 1.
@inline(never)
private func copyTimingInfosArray(_ sample: CMSampleBuffer, _ count: CMItemCount) -> SampleTimings? {
    guard count > 0 else {
        // A count of 0 still makes the second call, with no array, and its failure fails the read.
        let status = CMSampleBufferGetSampleTimingInfoArray(sample, entryCount: 0, arrayToFill: nil, entriesNeededOut: nil)
        return status == noErr ? .many([]) : nil
    }
    var timings = [CMSampleTimingInfo](repeating: CMSampleTimingInfo(), count: count)
    // The count was read above and the array has that many elements, so the call fills only the array.
    guard unsafe CMSampleBufferGetSampleTimingInfoArray(sample, entryCount: count, arrayToFill: &timings, entriesNeededOut: nil) == noErr
    else {
        return nil
    }
    return .many(timings)
}

// The timings of a sample buffer as an array; empty on failure or if the buffer carries none.
private func getSampleTimingInfoArray(_ sample: CMSampleBuffer) -> [CMSampleTimingInfo] {
    switch copyTimingInfos(sample) {
    case .one(let timing)?:
        [timing]
    case .many(let timings)?:
        timings
    case nil:
        []
    }
}

// The callee reads as many entries as the count it is given, from the local entry or from the array the call holds, and writes one
// reference to the out-parameter, a local.
private func copyWithNewTiming(_ sample: CMSampleBuffer, _ timings: SampleTimings) -> CMSampleBuffer? {
    guard case .one(var timing) = timings else {
        return copyWithNewTimingArray(sample, timings)
    }
    var copy: CMSampleBuffer?
    let status = unsafe CMSampleBufferCreateCopyWithNewTiming(
        allocator: kCFAllocatorDefault,
        sampleBuffer: sample,
        sampleTimingEntryCount: 1,
        sampleTimingArray: &timing,
        sampleBufferOut: &copy
    )
    return status == noErr ? copy : nil
}

@inline(never)
private func copyWithNewTimingArray(_ sample: CMSampleBuffer, _ timings: SampleTimings) -> CMSampleBuffer? {
    guard case .many(let timings) = timings else {
        return nil
    }
    var copy: CMSampleBuffer?
    let status: OSStatus
    if timings.isEmpty {
        // A count of 0 reads no entry, and the array is nil, and the callee writes one reference to a local.
        status = unsafe CMSampleBufferCreateCopyWithNewTiming(
            allocator: kCFAllocatorDefault,
            sampleBuffer: sample,
            sampleTimingEntryCount: 0,
            sampleTimingArray: nil,
            sampleBufferOut: &copy
        )
    } else {
        // The count is the array's own, so the callee reads only the array, and it writes one reference to a local.
        status = unsafe CMSampleBufferCreateCopyWithNewTiming(
            allocator: kCFAllocatorDefault,
            sampleBuffer: sample,
            sampleTimingEntryCount: timings.count,
            sampleTimingArray: timings,
            sampleBufferOut: &copy
        )
    }
    return status == noErr ? copy : nil
}

// The callee writes one reference to the out-parameter, a local.
private func copyOfSampleBuffer(_ sample: CMSampleBuffer) -> CMSampleBuffer? {
    var copy: CMSampleBuffer?
    let status = unsafe CMSampleBufferCreateCopy(allocator: kCFAllocatorDefault, sampleBuffer: sample, sampleBufferOut: &copy)
    return status == noErr ? copy : nil
}

// MARK: Walking the samples of a buffer

private func sampleBufferHasNoSampleSizes(_ sample: CMSampleBuffer) -> Bool {
    CMSampleBufferGetSampleSizeArray(sample, entryCount: 0, arrayToFill: nil, entriesNeededOut: nil)
        == kCMSampleBufferError_BufferHasNoSampleSizes
}

// A single-packet CMSampleBuffer that references a slice of a source block buffer. Used when the source carries per-packet sizes in the
// audio stream packet description array (the kCMSampleBufferError_BufferHasNoSampleSizes shape), where CoreMedia's walk of the
// sample-size array cannot be used.
private func createSinglePacketSampleBuffer(
    _ sourceBlockBuffer: CMBlockBuffer,
    _ formatDescription: CMFormatDescription,
    _ startOffset: Int64,
    _ dataByteSize: UInt32,
    _ timing: CMSampleTimingInfo
) -> CMSampleBuffer? {
    guard startOffset >= 0 else {
        return nil
    }
    let (subBlock, createStatus) = createEmptyBlockBuffer(capacity: 1)
    guard createStatus == kCMBlockBufferNoErr, let subBlock else {
        return nil
    }
    guard
        CMBlockBufferAppendBufferReference(
            subBlock,
            targetBBuf: sourceBlockBuffer,
            offsetToData: Int(startOffset),
            dataLength: Int(dataByteSize),
            flags: 0
        ) == kCMBlockBufferNoErr
    else {
        return nil
    }
    let (sampleBuffer, status) = makeReadySampleBuffer(
        data: subBlock,
        format: formatDescription,
        count: 1,
        timings: [timing],
        sizes: [Int(dataByteSize)]
    )
    return status == noErr ? sampleBuffer : nil
}

// Iterates over each sub-sample of a CMSampleBuffer. A buffer with no sample sizes (compressed audio that carries per-packet sizes in
// its packet descriptions, such as ADTS framing) is walked by its packet descriptions, with a sub-buffer synthesized for each packet
// that references the source block buffer. Returning a status other than noErr from the callback stops the walk, and is returned.
private func forEachSample(_ sample: CMSampleBuffer, _ callback: (CMSampleBuffer, Int) -> OSStatus) -> OSStatus {
    if !sampleBufferHasNoSampleSizes(sample) {
        return CMSampleBufferCallBlockForEachSample(sample) { subSample, index in
            callback(subSample, index)
        }
    }

    let numSamples = CMSampleBufferGetNumSamples(sample)
    let packetDescriptions = WebCore.getPacketDescriptions(sample)
    guard packetDescriptions.size() == numSamples else {
        return kCMSampleBufferError_CannotSubdivide
    }

    let timings = getSampleTimingInfoArray(sample)
    guard !timings.isEmpty else {
        return kCMSampleBufferError_CannotSubdivide
    }

    let isUniformTiming = timings.count == 1
    let baseTiming = timings[0]
    var runningPTS = baseTiming.presentationTimeStamp
    var runningDTS = baseTiming.decodeTimeStamp

    guard let formatDescription = CMSampleBufferGetFormatDescription(sample), let sourceBlockBuffer = CMSampleBufferGetDataBuffer(sample)
    else {
        return kCMSampleBufferError_CannotSubdivide
    }

    for index in 0..<numSamples {
        let timing =
            isUniformTiming
            ? CMSampleTimingInfo(duration: baseTiming.duration, presentationTimeStamp: runningPTS, decodeTimeStamp: runningDTS)
            : timings[index]
        if isUniformTiming && baseTiming.duration.isValid {
            if runningPTS.isValid {
                runningPTS = CMTimeAdd(runningPTS, baseTiming.duration)
            }
            if runningDTS.isValid {
                runningDTS = CMTimeAdd(runningDTS, baseTiming.duration)
            }
        }

        let description = packetDescriptions[index]
        guard
            let subSample = createSinglePacketSampleBuffer(
                sourceBlockBuffer,
                formatDescription,
                description.mStartOffset,
                description.mDataByteSize,
                timing
            )
        else {
            return kCMSampleBufferError_CannotSubdivide
        }

        let status = callback(subSample, index)
        if status != noErr {
            return status
        }
    }
    return noErr
}

// The callee writes one reference to the out-parameter, a local.
private func copyRangeOfSampleBuffer(_ sample: CMSampleBuffer, _ range: CFRange) -> CMSampleBuffer? {
    var copy: CMSampleBuffer?
    let status = unsafe CMSampleBufferCopySampleBufferForRange(
        allocator: kCFAllocatorDefault,
        sampleBuffer: sample,
        sampleRange: range,
        sampleBufferOut: &copy
    )
    return status == noErr ? copy : nil
}

// Copies a contiguous range of sub-samples out of a CMSampleBuffer into a new one. A buffer with no sample sizes is sliced by its packet
// descriptions. nil on failure.
private func copySampleBufferForRange(_ sample: CMSampleBuffer, _ range: CFRange) -> CMSampleBuffer? {
    if !sampleBufferHasNoSampleSizes(sample) {
        return copyRangeOfSampleBuffer(sample, range)
    }

    let numSamples = CMSampleBufferGetNumSamples(sample)
    guard range.location >= 0, range.length > 0, range.location + range.length <= numSamples else {
        return nil
    }

    let packetDescriptions = WebCore.getPacketDescriptions(sample)
    guard packetDescriptions.size() == numSamples else {
        return nil
    }

    let timings = getSampleTimingInfoArray(sample)
    guard !timings.isEmpty else {
        return nil
    }

    guard let formatDescription = CMSampleBufferGetFormatDescription(sample), let sourceBlockBuffer = CMSampleBufferGetDataBuffer(sample)
    else {
        return nil
    }

    let (subBlock, createStatus) = createEmptyBlockBuffer(capacity: UInt32(truncatingIfNeeded: range.length))
    guard createStatus == kCMBlockBufferNoErr, let subBlock else {
        return nil
    }

    var sampleSizes: [Int] = []
    sampleSizes.reserveCapacity(range.length)
    for offset in 0..<range.length {
        let description = packetDescriptions[range.location + offset]
        guard description.mStartOffset >= 0 else {
            return nil
        }
        guard
            CMBlockBufferAppendBufferReference(
                subBlock,
                targetBBuf: sourceBlockBuffer,
                offsetToData: Int(description.mStartOffset),
                dataLength: Int(description.mDataByteSize),
                flags: 0
            ) == kCMBlockBufferNoErr
        else {
            return nil
        }
        sampleSizes.append(Int(description.mDataByteSize))
    }

    var rangeTimings: [CMSampleTimingInfo]
    if timings.count == 1 {
        let baseTiming = timings[0]
        var uniformTimingForRange = baseTiming
        if baseTiming.duration.isValid {
            for _ in 0..<range.location {
                if uniformTimingForRange.presentationTimeStamp.isValid {
                    uniformTimingForRange.presentationTimeStamp = CMTimeAdd(
                        uniformTimingForRange.presentationTimeStamp,
                        baseTiming.duration
                    )
                }
                if uniformTimingForRange.decodeTimeStamp.isValid {
                    uniformTimingForRange.decodeTimeStamp = CMTimeAdd(uniformTimingForRange.decodeTimeStamp, baseTiming.duration)
                }
            }
        }
        rangeTimings = [uniformTimingForRange]
    } else {
        rangeTimings = Array(timings[range.location..<range.location + range.length])
    }

    let (sampleBuffer, status) = makeReadySampleBuffer(
        data: subBlock,
        format: formatDescription,
        count: range.length,
        timings: rangeTimings,
        sizes: sampleSizes
    )
    return status == noErr ? sampleBuffer : nil
}
