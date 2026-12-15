// Copyright (C) 2011 Google Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
internal import WebCore_Private.Core.IDBKey
internal import WebCore_Private.Core.IndexedDB
internal import WebCore_Private.Core.SwiftIDBTypes
internal import WebCore_Private.Core.ThreadSafeDataBuffer
internal import wtf
internal import wtf.Assertions

// IDBKey's validity and order, over the key's public accessors. The order is the one IDBKeyData's `<=>` has, with a
// null String equal to the empty one and a buffer with no data less than any other.

private protocol IDBKeyCodeUnit {
    var codeUnit: UInt16 { get }
}

extension UInt16: IDBKeyCodeUnit {
    fileprivate var codeUnit: UInt16 { self }
}

extension UInt8: IDBKeyCodeUnit {
    fileprivate var codeUnit: UInt16 { UInt16(self) }
}

extension WTF.Latin1Character: IDBKeyCodeUnit {
    fileprivate var codeUnit: UInt16 { UInt16(value) }
}

/// Two strings' code units, lexicographically (WTF's codePointCompare, which compares units, not code points).
private func compareCodeUnits<A: IDBKeyCodeUnit, B: IDBKeyCodeUnit>(_ a: Span<A>, _ b: Span<B>) -> Int {
    let count = Swift.min(a.count, b.count)
    for i in 0..<count {
        let x = a[i].codeUnit
        let y = b[i].codeUnit
        if x != y {
            return x < y ? -1 : 1
        }
    }
    return a.count == b.count ? 0 : (a.count < b.count ? -1 : 1)
}

private func compareStrings(_ a: borrowing WTF.String, _ b: borrowing WTF.String) -> Int {
    if a.is8Bit() {
        let x: Span<WTF.Latin1Character> = a.span8()
        if b.is8Bit() {
            return compareCodeUnits(x, b.span8())
        }
        return compareCodeUnits(x, b.checkedSpan16())
    }
    let x: Span<UInt16> = a.checkedSpan16()
    if b.is8Bit() {
        return compareCodeUnits(x, b.span8())
    }
    return compareCodeUnits(x, b.checkedSpan16())
}

private func compareBinary(_ a: borrowing WebCore.ThreadSafeDataBuffer, _ b: borrowing WebCore.ThreadSafeDataBuffer) -> Int {
    if !WebCore.threadSafeDataBufferHasData(b) {
        return WebCore.threadSafeDataBufferHasData(a) ? 1 : 0
    }
    if !WebCore.threadSafeDataBufferHasData(a) {
        return -1
    }
    return compareCodeUnits(WebCore.threadSafeDataBufferBytes(a), WebCore.threadSafeDataBufferBytes(b))
}

private func compareKeys(_ a: borrowing WebCore.IDBKey, _ b: borrowing WebCore.IDBKey) -> Int {
    let aType = a.type()
    let bType = b.type()
    if aType != bType {
        return bType.rawValue < aType.rawValue ? -1 : 1
    }

    switch aType {
    case .Array:
        let xCount = a.arrayCount
        let yCount = b.arrayCount
        for i in 0..<Swift.min(xCount, yCount) {
            let result = compareKeys(a.arrayElement(at: i), b.arrayElement(at: i))
            if result != 0 {
                return result
            }
        }
        return xCount == yCount ? 0 : (xCount < yCount ? -1 : 1)
    case .Binary:
        return compareBinary(a.binaryCopy, b.binaryCopy)
    case .String:
        return compareStrings(a.stringCopy, b.stringCopy)
    case .Date:
        return compareOrdered(a.date(), b.date())
    case .Number:
        return compareOrdered(a.number(), b.number())
    default:
        assertionFailure()
        return 0
    }
}

/// Two numbers or two dates as -1, 0 or 1; unordered ones (a NaN) stop the process, as weakOrderingCast does.
private func compareOrdered(_ x: Double, _ y: Double) -> Int {
    if x < y {
        return -1
    }
    if x > y {
        return 1
    }
    if x != y {
        WTFCrash()
    }
    return 0
}

// The key's array, string and buffer, read through the accessors that return a reference into the key.
extension WebCore.IDBKey {
    /// The number of keys in an array key.
    fileprivate var arrayCount: Int {
        // The key is borrowed for the read.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe Int(array().pointee.size())
        #else
        unsafe Int(__arrayUnsafe().pointee.size())
        #endif
    }

    /// The key at `index` in an array key; the array holds a reference to it, and Vector's operator[] crashes on an
    /// index out of range.
    fileprivate func arrayElement(at index: Int) -> WebCore.IDBKey {
        // The key is borrowed for the read, and the result is retained before it returns.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe array().pointee[index].get()
        #else
        unsafe __arrayUnsafe().pointee[index].get()
        #endif
    }

    /// A string key's string.
    fileprivate var stringCopy: WTF.String {
        // The key is borrowed for the read, and the string is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe string().pointee
        #else
        unsafe __stringUnsafe().pointee
        #endif
    }

    /// A binary key's buffer.
    fileprivate var binaryCopy: WebCore.ThreadSafeDataBuffer {
        // The key is borrowed for the read, and the buffer, which shares its data, is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe binary().pointee
        #else
        unsafe __binaryUnsafe().pointee
        #endif
    }
}

extension WebCore.IDBKey {
    /// Whether the key is not Invalid, and no key in it, if it is an array, is.
    @cxx
    @implementation
    public func isValid() -> Bool {
        switch type() {
        case .Invalid:
            return false
        case .Array:
            for i in 0..<arrayCount where !arrayElement(at: i).isValid() {
                return false
            }
            return true
        default:
            return true
        }
    }

    // FIXME: Spell the result std.weak_ordering once Swift looks through libc++'s inline namespace for it.
    /// The keys' order: by type first, then by value; a NaN stops the process.
    @cxx
    @implementation
    public func compare(_ other: borrowing WebCore.IDBKey) -> std.__1.weak_ordering {
        let result = compareKeys(self, other)
        if result < 0 {
            return std.__1.weak_ordering.less
        }
        return result > 0 ? std.__1.weak_ordering.greater : std.__1.weak_ordering.equivalent
    }

    /// Whether this key is ordered before `other`.
    @cxx
    @implementation
    public func isLessThan(_ other: borrowing WebCore.IDBKey) -> Bool {
        compareKeys(self, other) < 0
    }

    /// Whether this key is ordered with `other`, neither before nor after.
    @cxx
    @implementation
    public func isEqual(_ other: borrowing WebCore.IDBKey) -> Bool {
        compareKeys(self, other) == 0
    }
}
