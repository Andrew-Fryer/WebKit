// Copyright (C) 2018-2021 Apple Inc. All rights reserved.
// Copyright (C) 2025-2026 Apple Inc. All rights reserved.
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

import WebKit_Internal
import wtf

extension WTF.String {
    /// Return a `Swift.String` from this `WTF.String`.
    var description: Swift.String {
        // We could possibly make this quicker by treating a C++ span as
        // a Sequence. For now, we want to avoid unsafe as much as possible.
        #if hasFeature(Embedded)
        // FIXME: Embedded Swift has no CxxStdlib overlay, so no String.init(std.string); this decodes its bytes.
        Swift.String(decoding: WTF.makeUTF8CString(self).toStdString().map { UInt8(bitPattern: $0) }, as: Unicode.UTF8.self)
        #else
        Swift.String(WTF.makeUTF8CString(self).toStdString())
        #endif
    }
}

#if canImport(ObjectiveC)
import Foundation

extension WTF.String {
    /// Construct a `WTF.String` from an Objective-C argument as `WTF::String(NSString *)` does: the null string for nil.
    init(nullableNSString string: Swift.String?) {
        self = string.map { WTF.String($0 as NSString) } ?? WTF.String()
    }
}
#endif

// FIXME(rdar://164119356): conform to LosslessStringConvertible
// when this moves to WTF (requires members to be public)
extension WTF.String {
    /// Construct a `WTF.String` from a `Swift.String`.
    init(_ string: Swift.String) {
        // rdar://167712240 prevents us from simply writing
        // self = WTF.String.fromUTF8(swiftString.utf8CString.span);
        // withUTF8 lends the string's own UTF-8 (a small string's from the stack), so no array is made as
        // utf8CString would, and no terminating NUL is passed.
        // Safety - the buffer is valid for the duration of the closure, and the WTF::String takes a copy.
        var contiguous = string
        #if compiler(>=6.4)
        self = contiguous.withUTF8 { utf8 in
            // Safety: only reinterprets the UTF-8 bytes as CChar, which has the same size, inside the closure.
            unsafe utf8.withMemoryRebound(to: CChar.self) { ptr in
                guard let baseAddress = ptr.baseAddress else {
                    return WTF.String()
                }
                let cppspan = unsafe SpanConstChar(UnsafeBufferPointer(start: baseAddress, count: ptr.count))
                // Safety: the span covers the buffer, valid for the closure, and fromUTF8 copies it, as above.
                return unsafe WTF.String.fromUTF8(cppspan)
            }
        }
        #else
        // Safety: the buffer is valid inside the closure, which does not let it escape, as the comment above says.
        self = unsafe contiguous.withUTF8 { utf8 in
            // Safety: see above.
            unsafe utf8.withMemoryRebound(to: CChar.self) { ptr in
                guard let baseAddress = ptr.baseAddress else {
                    return WTF.String()
                }
                let cppspan = unsafe SpanConstChar(UnsafeBufferPointer(start: baseAddress, count: ptr.count))
                // Safety: see above.
                return unsafe WTF.String.fromUTF8(cppspan)
            }
        }
        #endif
    }
}

extension WTF.String {
    /// The UTF-16 code units of this string, exactly as stored: nothing is decoded, so a lone surrogate stays itself.
    var utf16Units: [UInt16] {
        var units: [UInt16] = []
        units.reserveCapacity(Int(length()))
        if is8Bit() {
            let characters: Span<WTF.Latin1Character> = span8()
            for index in characters.indices {
                units.append(UInt16(characters[index].value))
            }
        } else {
            let characters: Span<UInt16> = checkedSpan16()
            for index in characters.indices {
                units.append(characters[index])
            }
        }
        return units
    }

    /// Construct a `WTF.String` from UTF-16 code units, exactly.
    init(utf16Units units: [UInt16]) {
        self = WTF.makeStringFromUTF16Characters(units.span)
    }

    // FIXME: WTF.String(_: Swift.String) ends its result with U+0000 when built with Swift 6.4 or later; use it once it does not.
    /// Construct a `WTF.String` from UTF-8 bytes as `String::fromUTF8` or an ASCIILiteral does.
    ///
    /// The result is the empty string when `string` is empty, an 8-bit string when it is ASCII, and a 16-bit string
    /// otherwise.
    init(fromUTF8 string: Swift.String) {
        let bytes: Span<UInt8> = string.utf8.span
        if bytes.isEmpty {
            self = WTF.String(utf16Units: [])
            return
        }
        let isASCII = string.utf8.allSatisfy { $0 < 0x80 }
        if isASCII {
            self = WTF.String(WTF.latin1CharactersOfBytes(bytes))
        } else {
            self = WTF.String(utf16Units: Array(string.utf16))
        }
    }

    /// The UTF-16 code units of this string, or nil for the null string.
    var nullableUTF16Units: [UInt16]? {
        isNull() ? nil : utf16Units
    }

    /// Construct a `WTF.String` from UTF-16 code units, or the null string from nil.
    init(nullableUTF16Units units: [UInt16]?) {
        self = units.map { WTF.String(utf16Units: $0) } ?? WTF.String()
    }

    /// Whether this string's UTF-16 code units start with `prefix`.
    func hasPrefix(utf16Units prefix: [UInt16]) -> Bool {
        utf16Units.starts(with: prefix)
    }

    /// Whether this string's UTF-16 code units end with `suffix`.
    func hasSuffix(utf16Units suffix: [UInt16]) -> Bool {
        utf16Units.suffix(suffix.count).elementsEqual(suffix)
    }

    /// WTF's String ==, with nil for the null string, which equals only itself.
    func isEqual(utf16Units units: [UInt16]?) -> Bool {
        guard let units else {
            return isNull()
        }
        guard !isNull() && Int(length()) == units.count else {
            return false
        }
        if is8Bit() {
            let characters: Span<WTF.Latin1Character> = span8()
            for index in characters.indices where UInt16(characters[index].value) != units[index] {
                return false
            }
            return true
        }
        let characters: Span<UInt16> = checkedSpan16()
        for index in characters.indices where characters[index] != units[index] {
            return false
        }
        return true
    }

    /// WTF's String == with an ASCIILiteral, for an ASCII `literal`.
    ///
    /// The code units are compared in place, so no string is made. The null string equals no literal.
    /// A `literal` with an embedded NUL compares every byte, where WTF's `_s` literal stops at the NUL.
    func equalsASCII(_ literal: Swift.String) -> Bool {
        let utf8 = literal.utf8
        let ascii: Span<UInt8> = utf8.span
        guard !isNull() && Int(length()) == ascii.count else {
            return false
        }
        if is8Bit() {
            let characters: Span<WTF.Latin1Character> = span8()
            for index in ascii.indices where UInt16(characters[index].value) != UInt16(ascii[index]) {
                return false
            }
            return true
        }
        let characters: Span<UInt16> = checkedSpan16()
        for index in ascii.indices where characters[index] != UInt16(ascii[index]) {
            return false
        }
        return true
    }
}

extension Collection where Element: UnsignedInteger {
    /// WTF's `parseInteger` for an unsigned type.
    func parseUnsignedInteger<Value: FixedWidthInteger & UnsignedInteger>() -> Value? {
        func isUnicodeCompatibleASCIIWhitespace(_ unit: some UnsignedInteger) -> Bool {
            unit == 0x20 || (unit >= 0x09 && unit <= 0x0D)
        }
        func isDigit(_ unit: some UnsignedInteger) -> Bool {
            unit >= 0x30 && unit <= 0x39
        }
        var index = startIndex
        while index < endIndex && isUnicodeCompatibleASCIIWhitespace(self[index]) {
            formIndex(after: &index)
        }
        if index < endIndex && self[index] == 0x2B {
            formIndex(after: &index)
        }
        guard index < endIndex && isDigit(self[index]) else {
            return nil
        }
        var value: Value = 0
        while index < endIndex && isDigit(self[index]) {
            let (product, productOverflow) = value.multipliedReportingOverflow(by: 10)
            let (sum, sumOverflow) = product.addingReportingOverflow(Value(self[index] - 0x30))
            if productOverflow || sumOverflow {
                return nil
            }
            value = sum
            formIndex(after: &index)
        }
        while index < endIndex && isUnicodeCompatibleASCIIWhitespace(self[index]) {
            formIndex(after: &index)
        }
        return index == endIndex ? value : nil
    }
}

// FIXME(rdar://164119356)): conform to ExpressibleByStringLiteral
// when this moves to WTF (requires members to be public)
extension WTF.String {
    /// Construct a `WTF.String` from a string literal.
    init(stringLiteral: Swift.String) {
        self.init(stringLiteral)
    }
}
