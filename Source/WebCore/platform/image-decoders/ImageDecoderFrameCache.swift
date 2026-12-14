// Copyright (C) 2006, 2016 Apple Inc. All rights reserved.
// Copyright (C) 2008-2009 Torch Mobile, Inc.
// Copyright (C) Research In Motion Limited 2009-2010. All rights reserved.
// Copyright (C) 2009 Nokia Corporation and/or its subsidiary(-ies)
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

internal import WebCore_Private.Core.ImageBackingStore
internal import WebCore_Private.Core.IntSize
internal import WebCore_Private.ImageDecoderSwiftTypes

// MARK: - A frame

/// A frame's backing store, with the only writable view of its pixels, and
/// the store's size and frame rect.
struct ImageDecoderFrameStore: ~Copyable {
    var owner: WebCore.ImageBackingStorePixelOwner
    let size: PixelSize
    let premultiplyAlpha: Bool
    var frameRect: PixelRect

    /// ImageBackingStore::create(size, premultiplyAlpha).
    init?(size: PixelSize, premultiplyAlpha: Bool) {
        let owner = WebCore.ImageBackingStorePixelOwner.create(
            WebCore.IntSize(size.width, size.height),
            premultiplyAlpha
        )
        guard owner.store() != nil else {
            return nil
        }
        self.owner = owner
        self.size = size
        self.premultiplyAlpha = premultiplyAlpha
        self.frameRect = PixelRect(size: size)
    }

    /// A copy of the pixels, the size and the frame rect of `other`, made
    /// without the zero fill of a new store.
    init?(copying other: borrowing ImageDecoderFrameStore) {
        let owner = other.owner.copy()
        guard owner.store() != nil else {
            return nil
        }
        self.owner = owner
        self.size = other.size
        self.premultiplyAlpha = other.premultiplyAlpha
        self.frameRect = other.frameRect
    }
}

/// What the format decoders read of a frame: its status, disposal method and
/// alpha, and its backing store's size and frame rect, which are zero when it
/// has no backing store.
struct ImageDecoderCachedFrameInfo {
    var status: FrameStatus
    var disposalMethod: FrameDisposalMethod
    var hasAlpha: Bool
    var hasBackingStore: Bool
    var storeSize: PixelSize
    var rect: PixelRect
}

/// One frame: its status, timing, disposal and backing store.
struct ImageDecoderFrame: ~Copyable {
    var decodingStatus = FrameStatus.invalid
    var disposalMethod = FrameDisposalMethod.unspecified
    /// In seconds.
    var duration: Double = 0
    var hasAlpha = true
    var store: ImageDecoderFrameStore?

    var isComplete: Bool { decodingStatus == FrameStatus.complete }

    /// A frame with no backing store has no metadata, and a backing store is
    /// never empty.
    var hasAlphaOrNoMetadata: Bool { store == nil || hasAlpha }

    var info: ImageDecoderCachedFrameInfo {
        var info = ImageDecoderCachedFrameInfo(
            status: decodingStatus,
            disposalMethod: disposalMethod,
            hasAlpha: hasAlphaOrNoMetadata,
            hasBackingStore: false,
            storeSize: PixelSize(width: 0, height: 0),
            rect: PixelRect(x: 0, y: 0, width: 0, height: 0)
        )
        switch store {
        case .some(let store):
            info.hasBackingStore = true
            info.storeSize = store.size
            info.rect = store.frameRect
        case .none:
            break
        }
        return info
    }
}

// MARK: - The frame cache

/// The decoder's frame cache, size and status, which the format
/// decoders read and write with the decoder's lock held.
struct ImageDecoderFrameCache: ~Copyable {
    /// The raw value of an EncodedDataStatus.
    private(set) var encodedDataStatus = DecoderStatus.typeAvailable
    private var storedSize = PixelSize(width: 0, height: 0)
    /// Internal for GIF's row writer, which takes the pixel span of a frame in place. It keeps `withPixels`'s
    /// invariant: the span is taken through an `inout` access to `frames[i].store!.owner` that is held for the span's
    /// whole life, so the store stays alive at its length and no second writable view exists.
    var frames = UniqueArray<ImageDecoderFrame>()
    let premultiplyAlpha: Bool

    init(premultiplyAlpha: Bool) {
        self.premultiplyAlpha = premultiplyAlpha
    }

    /// The image size once it is available, else zero.
    var size: WebCore.ImageDecoderSize {
        isSizeAvailable() ? storedSize.imageDecoderSize : WebCore.ImageDecoderSize(width: 0, height: 0)
    }

    func failed() -> Bool {
        encodedDataStatus == DecoderStatus.error
    }

    func isSizeAvailable() -> Bool {
        encodedDataStatus >= DecoderStatus.sizeAvailable
    }

    func isAllDataReceived() -> Bool {
        encodedDataStatus == DecoderStatus.complete
    }

    mutating func setComplete() {
        encodedDataStatus = DecoderStatus.complete
    }

    /// Sets the "decode failure" flag.
    ///
    /// For caller convenience (since so many
    /// callers want to return false after calling this), returns false.
    @discardableResult
    mutating func setFailed() -> Bool {
        encodedDataStatus = DecoderStatus.error
        return false
    }

    /// Returns whether the size is legal (i.e. not going to result in overflow
    /// elsewhere).
    ///
    /// If not, marks decoding as failed.
    mutating func setSize(_ newSize: WebCore.ImageDecoderSize) -> Bool {
        if Self.isOverSize(newSize) {
            return setFailed()
        }
        storedSize = PixelSize(newSize)
        encodedDataStatus = DecoderStatus.sizeAvailable
        return true
    }

    /// ImageBackingStore::isOverSize: whether a store of `size` is too large to
    /// decode, by the port's image size limit and the 2^29 - 1 pixel cap.
    static func isOverSize(_ size: WebCore.ImageDecoderSize) -> Bool {
        #if USE_CAIRO
        // Cairo cannot handle images bigger than 32768 (pixman's 16.16 representation).
        if size.width > WebCore.cairoMaxImageSize || size.height > WebCore.cairoMaxImageSize {
            return true
        }
        #endif
        // unsigned long long(width) * unsigned long long(height): a negative dimension (a 2^31 JPEG XL width truncated
        // to int) sign-extends, and the product wraps, as in ImageBackingStore::isOverSize.
        let maxPixels: UInt64 = (1 << 29) - 1
        return UInt64(bitPattern: Int64(size.width)) &* UInt64(bitPattern: Int64(size.height)) > maxPixels
    }

    func frameCount() -> Int {
        frames.count
    }

    /// Vector::resize: new frames are empty.
    mutating func setFrameCount(_ count: Int) {
        if count < frames.count {
            frames.removeLast(frames.count - count)
        }
        while frames.count < count {
            frames.append(ImageDecoderFrame())
        }
    }

    func frameInfo(_ index: Int) -> ImageDecoderCachedFrameInfo {
        frames[index].info
    }

    func frameStatus(_ index: Int) -> FrameStatus {
        frames[index].decodingStatus
    }

    func isFrameComplete(_ index: Int) -> Bool {
        frames[index].isComplete
    }

    func frameHasAlpha(_ index: Int) -> Bool {
        frames[index].hasAlphaOrNoMetadata
    }

    func frameDuration(_ index: Int) -> Double {
        frames[index].duration
    }

    func frameHasBackingStore(_ index: Int) -> Bool {
        frames[index].store != nil
    }

    /// The backing store size of frame `index`, or nil when it has none.
    func frameStoreSize(_ index: Int) -> PixelSize? {
        switch frames[index].store {
        case .some(let store):
            return store.size
        case .none:
            return nil
        }
    }

    /// The shared reference to the backing store of frame `index`.
    func frameBackingStore(_ index: Int) -> WebCore.ImageBackingStore? {
        switch frames[index].store {
        case .some(let store):
            return store.owner.store()
        case .none:
            return nil
        }
    }

    mutating func setDecodingStatus(_ index: Int, _ status: FrameStatus) {
        frames[index].decodingStatus = status
    }

    /// Sets the status to Complete, the duration and the disposal method.
    mutating func completeFrame(_ index: Int, _ durationInMilliseconds: UInt32, _ disposalMethod: FrameDisposalMethod) {
        frames[index].decodingStatus = .complete
        // Seconds::fromMilliseconds.
        frames[index].duration = Double(durationInMilliseconds) / 1000
        frames[index].disposalMethod = disposalMethod
    }

    mutating func setHasAlpha(_ index: Int, _ hasAlpha: Bool) {
        frames[index].hasAlpha = hasAlpha
    }

    mutating func setDuration(_ index: Int, seconds: Double) {
        frames[index].duration = seconds
    }

    mutating func setDisposalMethod(_ index: Int, _ disposalMethod: FrameDisposalMethod) {
        frames[index].disposalMethod = disposalMethod
    }

    /// ImageBackingStore::setFrameRect, on a frame with a backing store.
    mutating func setFrameRect(_ index: Int, _ rect: WebCore.ImageDecoderRect) {
        precondition(frames[index].store != nil, "the frame has no backing store")
        // The unwrap reaches the store in place, where a binding would move it out.
        // swift-format-ignore: NeverForceUnwrap
        frames[index].store!.frameRect = PixelRect(rect)
    }

    /// Gives frame `index` a backing store of `size`.
    mutating func initialize(_ index: Int, _ size: WebCore.ImageDecoderSize) -> Bool {
        let size = PixelSize(size)
        if size.isEmpty {
            return false
        }
        frames[index].store = ImageDecoderFrameStore(size: size, premultiplyAlpha: premultiplyAlpha)
        return frames[index].store != nil
    }

    /// Gives frame `index` a copy of the backing store of frame `sourceIndex`,
    /// which must have one.
    mutating func initializeFromFrame(_ index: Int, _ sourceIndex: Int) -> Bool {
        if index == sourceIndex {
            return true
        }
        guard let copy = copyStore(of: sourceIndex) else {
            frames[index].store = nil
            return false
        }
        frames[index].store = consume copy
        return frames[index].store != nil
    }

    /// A copy of the backing store of frame `index`, which must have one, or
    /// nil if the copy cannot be allocated.
    func copyStore(of index: Int) -> ImageDecoderFrameStore? {
        switch frames[index].store {
        case .some(let source):
            return ImageDecoderFrameStore(copying: source)
        case .none:
            preconditionFailure("the source frame has no backing store")
        }
    }

    /// Sets frame `index` from a frame of another decoder whose backing store,
    /// if it has one, is `store`.
    mutating func setFrame(
        _ index: Int,
        status: FrameStatus,
        disposalMethod: FrameDisposalMethod,
        duration: Double,
        hasAlpha: Bool,
        store: consuming ImageDecoderFrameStore?
    ) {
        frames[index].decodingStatus = status
        frames[index].disposalMethod = disposalMethod
        frames[index].duration = duration
        frames[index].hasAlpha = hasAlpha
        frames[index].store = store
    }

    /// Empties frame `index`.
    mutating func clear(_ index: Int) {
        frames[index] = ImageDecoderFrame()
    }

    /// Runs `body` on the pixels of frame `index`, which must have a backing
    /// store.
    mutating func withPixels<Result>(
        _ index: Int,
        _ body: (inout MutableSpan<UInt32>) -> Result
    ) -> Result {
        // In place: moving the store out and back runs the C++ owner's move
        // constructor and destructor twice.
        precondition(frames[index].store != nil, "the frame has no backing store")
        // swift-format-ignore: NeverForceUnwrap
        var pixels: MutableSpan<UInt32> = WebCore.imageBackingStorePixels(&frames[index].store!.owner)
        return body(&pixels)
    }
}
