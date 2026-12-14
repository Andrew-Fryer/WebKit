// Copyright (C) 2003 Lars Knoll (knoll@kde.org)
// Copyright (C) 2005 Allan Sandfeld Jensen (kde@carewolf.com)
// Copyright (C) 2004-2012, 2016, 2026 Apple Inc. All rights reserved.
// Copyright (C) 2007 Nicholas Shanks <webkit@nickshanks.com>
// Copyright (C) 2008 Eric Seidel <eric@webkit.org>
// Copyright (C) 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
// Copyright (C) 2012 Adobe Systems Incorporated. All rights reserved.
// Copyright (C) 2012 Intel Corporation. All rights reserved.
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Library General Public
// License as published by the Free Software Foundation; either
// version 2 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Library General Public License for more details.
//
// You should have received a copy of the GNU Library General Public License
// along with this library; see the file COPYING.LIB.  If not, write to
// the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
// Boston, MA 02110-1301, USA.

// FIXME: Remove these imports once Swift C++ operator lookup no longer requires modules referenced by unrelated WebCore headers.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif
internal import wtf.Core.Stopwatch

internal import WebCore_Private.Core.CSSOMSwiftInterop

internal func cssomEmptyWTFString() -> WTF.String {
    var builder = WTF.StringBuilder()
    return WebCore.cssomStringOf(&builder)
}

// MARK: - Character Constants & Classification

private let cssMarkupHyphenMinus: UInt32 = 0x002D
private let cssMarkupLowLine: UInt32 = 0x005F
private let cssMarkupQuotationMark: UInt32 = 0x0022
private let cssMarkupApostrophe: UInt32 = 0x0027
private let cssMarkupLeftParenthesis: UInt32 = 0x0028
private let cssMarkupRightParenthesis: UInt32 = 0x0029
private let cssMarkupReverseSolidus: UInt32 = 0x005C
private let cssMarkupDeleteCharacter: UInt32 = 0x007F
private let cssMarkupReplacementCharacter: UInt16 = 0xFFFD

@inline(always)
private func isASCIIAlpha(_ c: UInt32) -> Bool {
    (c >= 0x41 && c <= 0x5A) || (c >= 0x61 && c <= 0x7A)
}

@inline(always)
private func isASCIIDigit(_ c: UInt32) -> Bool {
    c >= 0x30 && c <= 0x39
}

@inline(always)
private func isASCIIWhitespace(_ c: UInt32) -> Bool {
    c == 0x20 || c == 0x09 || c == 0x0A || c == 0x0D || c == 0x0C
}

// https://drafts.csswg.org/css-syntax-3/#newline
@inline(always)
private func isCSSNewline(_ c: UInt32) -> Bool {
    c == 0x0A || c == 0x0D || c == 0x0C
}

// https://drafts.csswg.org/css-syntax-3/#non-printable-code-point
@inline(always)
private func isNonPrintableCodePoint(_ c: UInt32) -> Bool {
    c <= 0x08 || c == 0x0B || (c >= 0x0E && c <= 0x1F) || c == cssMarkupDeleteCharacter
}

// http://dev.w3.org/csswg/css-syntax/#name-start-code-point
@inline(always)
private func isNameStartCodePoint(_ c: UInt32) -> Bool {
    isASCIIAlpha(c) || c == cssMarkupLowLine || c >= 0x80
}

// http://dev.w3.org/csswg/css-syntax/#name-code-point
@inline(always)
private func isNameCodePoint(_ c: UInt32) -> Bool {
    isNameStartCodePoint(c) || isASCIIDigit(c) || c == cssMarkupHyphenMinus
}

// MARK: - String Builder

private struct CSSMarkupStringBuilder: ~Copyable {
    private static var inlineCapacity: Int { 128 }

    private var inlineBytes = InlineArray<128, UInt8>(repeating: 0)
    private var bytes: [UInt8] = []
    private var utf16: [UInt16] = []
    private var length = 0
    private var is8Bit = true

    init() { }

    @inline(always)
    mutating func append(latin1 byte: UInt8) {
        if is8Bit {
            let end = length + 1
            if bytes.isEmpty && end <= CSSMarkupStringBuilder.inlineCapacity {
                inlineBytes[length] = byte
            } else {
                ensureBytesCapacity(end)
                bytes[length] = byte
            }
            length = end
            return
        }
        utf16.append(UInt16(byte))
        length += 1
    }

    @inline(always)
    mutating func append(utf16 unit: UInt16) {
        if is8Bit {
            widenToUTF16()
        }
        utf16.append(unit)
        length += 1
    }

    @inline(always)
    mutating func append(codePoint c: UInt32) {
        if c <= 0xFF {
            append(latin1: UInt8(c))
        } else if c <= 0xFFFF {
            append(utf16: UInt16(c))
        } else {
            // c is a supplementary Unicode scalar (0x10000...0x10FFFF); avoids overflow trap in UTF-16 encoding.
            let lead = UInt16((c >> 10) &+ 0xD7C0)
            let trail = UInt16((c & 0x3FF) &+ 0xDC00)
            append(utf16: lead)
            append(utf16: trail)
        }
    }

    func toString() -> WTF.String {
        if length == 0 {
            return cssomEmptyWTFString()
        }
        if !is8Bit {
            return WTF.String(utf16.span.extracting(0..<length))
        }
        if bytes.isEmpty {
            return WTF.String(WTF.latin1CharactersOfBytes(inlineBytes.span.extracting(0..<length)))
        }
        return WTF.String(WTF.latin1CharactersOfBytes(bytes.span.extracting(0..<length)))
    }

    private mutating func ensureBytesCapacity(_ required: Int) {
        if bytes.isEmpty {
            bytes = Array(repeating: 0, count: Swift.max(required, CSSMarkupStringBuilder.inlineCapacity * 2))
            for index in 0..<length {
                bytes[index] = inlineBytes[index]
            }
            return
        }
        if bytes.count < required {
            let newCount = Swift.max(required, bytes.count * 2)
            bytes.append(contentsOf: repeatElement(0, count: newCount - bytes.count))
        }
    }

    @inline(never)
    private mutating func widenToUTF16() {
        utf16.reserveCapacity(length + 16)
        if bytes.isEmpty {
            for index in 0..<length {
                utf16.append(UInt16(inlineBytes[index]))
            }
        } else {
            for index in 0..<length {
                utf16.append(UInt16(bytes[index]))
            }
        }
        is8Bit = false
    }
}

@inline(always)
private func serializeCharacter(_ builder: inout CSSMarkupStringBuilder, _ c: UInt32) {
    builder.append(latin1: 0x5C) // '\\'
    builder.append(codePoint: c)
}

private func serializeCharacterAsEscapeSequence(_ builder: inout CSSMarkupStringBuilder, _ c: UInt32) {
    builder.append(latin1: 0x5C) // '\\'

    var digits = [8 of UInt8](repeating: 0)
    var digitCount = 0
    var remaining = c
    repeat {
        let nibble = UInt8(remaining & 0xF)
        // nibble is in 0...15; avoids overflow trap in inner hex escape loop.
        digits[digitCount] = nibble < 10 ? (0x30 &+ nibble) : (0x61 &+ (nibble &- 10))
        digitCount += 1
        remaining >>= 4
    } while remaining != 0

    while digitCount > 0 {
        digitCount -= 1
        builder.append(latin1: digits[digitCount])
    }

    builder.append(latin1: 0x20) // ' '
}

// MARK: - Code Point Decoding

@inline(always)
private func nextCodePoint(_ units: Span<UInt8>, at index: inout Int) -> UInt32 {
    let c = UInt32(units[index])
    index += 1
    return c
}

@inline(always)
private func nextCodePoint(_ units: Span<WTF.Latin1Character>, at index: inout Int) -> UInt32 {
    let c = UInt32(units[index].value)
    index += 1
    return c
}

@inline(always)
private func nextCodePoint(_ units: Span<UInt16>, at index: inout Int) -> UInt32 {
    let first = units[index]
    index += 1
    if first >= 0xD800 && first <= 0xDBFF && index < units.count {
        let second = units[index]
        if second >= 0xDC00 && second <= 0xDFFF {
            index += 1
            // first is in 0xD800...0xDBFF and second in 0xDC00...0xDFFF; avoids overflow trap in surrogate decoding.
            return ((UInt32(first) &- 0xD800) << 10) &+ (UInt32(second) &- 0xDC00) &+ 0x10000
        }
    }
    return UInt32(first)
}

// MARK: - serializeIdentifier

private func serializeIdentifier8(_ chars: Span<WTF.Latin1Character>, skipStartChecks: Bool) -> WTF.String {
    var builder = CSSMarkupStringBuilder()
    var isFirst = !skipStartChecks
    var isSecond = false
    var isFirstCharHyphen = false
    var index = 0
    let count = chars.count

    while index < count {
        let c = nextCodePoint(chars, at: &index)

        if c == 0 {
            builder.append(utf16: cssMarkupReplacementCharacter)
        } else if c <= 0x1F || c == cssMarkupDeleteCharacter || (isASCIIDigit(c) && (isFirst || (isSecond && isFirstCharHyphen))) {
            serializeCharacterAsEscapeSequence(&builder, c)
        } else if c == cssMarkupHyphenMinus && isFirst && index == count {
            serializeCharacter(&builder, c)
        } else if c >= 0x80 || c == cssMarkupHyphenMinus || c == cssMarkupLowLine || isASCIIDigit(c) || isASCIIAlpha(c) {
            builder.append(codePoint: c)
        } else {
            serializeCharacter(&builder, c)
        }

        if isFirst {
            isFirst = false
            isSecond = true
            isFirstCharHyphen = (c == cssMarkupHyphenMinus)
        } else if isSecond {
            isSecond = false
        }
    }

    return builder.toString()
}

private func serializeIdentifier16(_ chars: Span<UInt16>, skipStartChecks: Bool) -> WTF.String {
    var builder = CSSMarkupStringBuilder()
    var isFirst = !skipStartChecks
    var isSecond = false
    var isFirstCharHyphen = false
    var index = 0
    let count = chars.count

    while index < count {
        let c = nextCodePoint(chars, at: &index)

        if c == 0 {
            builder.append(utf16: cssMarkupReplacementCharacter)
        } else if c <= 0x1F || c == cssMarkupDeleteCharacter || (isASCIIDigit(c) && (isFirst || (isSecond && isFirstCharHyphen))) {
            serializeCharacterAsEscapeSequence(&builder, c)
        } else if c == cssMarkupHyphenMinus && isFirst && index == count {
            serializeCharacter(&builder, c)
        } else if c >= 0x80 || c == cssMarkupHyphenMinus || c == cssMarkupLowLine || isASCIIDigit(c) || isASCIIAlpha(c) {
            builder.append(codePoint: c)
        } else {
            serializeCharacter(&builder, c)
        }

        if isFirst {
            isFirst = false
            isSecond = true
            isFirstCharHyphen = (c == cssMarkupHyphenMinus)
        } else if isSecond {
            isSecond = false
        }
    }

    return builder.toString()
}

// MARK: - serializeString

private func serializeString8(_ chars: Span<WTF.Latin1Character>) -> WTF.String {
    var builder = CSSMarkupStringBuilder()
    builder.append(latin1: 0x22) // '"'

    var index = 0
    while index < chars.count {
        let c = nextCodePoint(chars, at: &index)
        if c <= 0x1F || c == cssMarkupDeleteCharacter {
            serializeCharacterAsEscapeSequence(&builder, c)
        } else if c == cssMarkupQuotationMark || c == cssMarkupReverseSolidus {
            serializeCharacter(&builder, c)
        } else {
            builder.append(codePoint: c)
        }
    }

    builder.append(latin1: 0x22) // '"'
    return builder.toString()
}

private func serializeString16(_ chars: Span<UInt16>) -> WTF.String {
    var builder = CSSMarkupStringBuilder()
    builder.append(latin1: 0x22) // '"'

    var index = 0
    while index < chars.count {
        let c = nextCodePoint(chars, at: &index)
        if c <= 0x1F || c == cssMarkupDeleteCharacter {
            serializeCharacterAsEscapeSequence(&builder, c)
        } else if c == cssMarkupQuotationMark || c == cssMarkupReverseSolidus {
            serializeCharacter(&builder, c)
        } else {
            builder.append(codePoint: c)
        }
    }

    builder.append(latin1: 0x22) // '"'
    return builder.toString()
}

// MARK: - serializeURLTokenValue

// https://drafts.csswg.org/css-syntax-3/#consume-url-token
private func serializeURLTokenValue8(_ chars: Span<UInt8>) -> WTF.String {
    var builder = CSSMarkupStringBuilder()

    var index = 0
    while index < chars.count {
        let c = nextCodePoint(chars, at: &index)
        if c == 0 {
            builder.append(utf16: cssMarkupReplacementCharacter)
        } else if isNonPrintableCodePoint(c) || isCSSNewline(c) {
            serializeCharacterAsEscapeSequence(&builder, c)
        } else if c == cssMarkupQuotationMark || c == cssMarkupApostrophe || c == cssMarkupLeftParenthesis
            || c == cssMarkupRightParenthesis || c == cssMarkupReverseSolidus || isASCIIWhitespace(c)
        {
            serializeCharacter(&builder, c)
        } else {
            builder.append(codePoint: c)
        }
    }

    return builder.toString()
}

private func serializeURLTokenValue16(_ chars: Span<UInt16>) -> WTF.String {
    var builder = CSSMarkupStringBuilder()

    var index = 0
    while index < chars.count {
        let c = nextCodePoint(chars, at: &index)
        if c == 0 {
            builder.append(utf16: cssMarkupReplacementCharacter)
        } else if isNonPrintableCodePoint(c) || isCSSNewline(c) {
            serializeCharacterAsEscapeSequence(&builder, c)
        } else if c == cssMarkupQuotationMark || c == cssMarkupApostrophe || c == cssMarkupLeftParenthesis
            || c == cssMarkupRightParenthesis || c == cssMarkupReverseSolidus || isASCIIWhitespace(c)
        {
            serializeCharacter(&builder, c)
        } else {
            builder.append(codePoint: c)
        }
    }

    return builder.toString()
}

// MARK: - shouldQuoteFontFamily

private func isGenericFontFamilyKeyword(_ valueID: WebCore.CSSValueID) -> Bool {
    switch valueID {
    case .Serif, .SansSerif, .Cursive, .Fantasy, .Monospace, .SystemUi, .WebkitPictograph, .Math:
        return true
    default:
        return false
    }
}

private func equalsIgnoringASCIICase<CodeUnit: FixedWidthInteger & UnsignedInteger>(
    _ chars: Span<CodeUnit>,
    _ lowerASCII: Swift.String
) -> Bool {
    let expected = lowerASCII.utf8
    guard chars.count == expected.count else {
        return false
    }
    var index = 0
    for expectedByte in expected {
        let unit = UInt32(chars[index])
        let lowered = (unit >= 0x41 && unit <= 0x5A) ? (unit | 0x20) : unit
        if lowered != UInt32(expectedByte) {
            return false
        }
        index += 1
    }
    return true
}

// "ident" from the CSS tokenizer, minus backslash-escape sequences
private func isCSSTokenizerIdentifier<CodeUnit: FixedWidthInteger & UnsignedInteger>(_ chars: Span<CodeUnit>) -> Bool {
    let count = chars.count
    guard count > 0 else {
        return false
    }

    var index = 0
    // -?
    while index < count && UInt32(chars[index]) == cssMarkupHyphenMinus {
        index += 1
    }

    // {nmstart}
    guard index < count && isNameStartCodePoint(UInt32(chars[index])) else {
        return false
    }
    index += 1

    // {nmchar}*
    while index < count && isNameCodePoint(UInt32(chars[index])) {
        index += 1
    }

    return index == count
}

private func isInvalidCustomIdentifierWord<CodeUnit: FixedWidthInteger & UnsignedInteger>(_ word: Span<CodeUnit>) -> Bool {
    switch word.count {
    case 5:
        return equalsIgnoringASCIICase(word, "unset")
    case 6:
        return equalsIgnoringASCIICase(word, "revert")
    case 7:
        return equalsIgnoringASCIICase(word, "initial")
            || equalsIgnoringASCIICase(word, "inherit")
            || equalsIgnoringASCIICase(word, "default")
    case 11:
        return equalsIgnoringASCIICase(word, "revert-rule")
    case 12:
        return equalsIgnoringASCIICase(word, "revert-layer")
    default:
        return false
    }
}

private func isGenericFontFamilyWord<CodeUnit: FixedWidthInteger & UnsignedInteger>(_ word: Span<CodeUnit>) -> Bool {
    switch word.count {
    case 4:
        return equalsIgnoringASCIICase(word, "math")
    case 5:
        return equalsIgnoringASCIICase(word, "serif")
    case 7:
        return equalsIgnoringASCIICase(word, "cursive")
            || equalsIgnoringASCIICase(word, "fantasy")
    case 9:
        return equalsIgnoringASCIICase(word, "monospace")
            || equalsIgnoringASCIICase(word, "system-ui")
    case 10:
        return equalsIgnoringASCIICase(word, "sans-serif")
    case 18:
        return equalsIgnoringASCIICase(word, "-webkit-pictograph")
    default:
        return false
    }
}

private func shouldQuoteFontFamily<CodeUnit: FixedWidthInteger & UnsignedInteger>(
    _ chars: Span<CodeUnit>,
    _ stringID: WebCore.CSSValueID
) -> Bool {
    // Font family names that match CSS-wide keywords, 'default', or generic
    // family keywords must be quoted to prevent confusion with the keywords
    // of the same names.
    // https://www.w3.org/TR/css-fonts-4/#family-name-syntax
    //
    // FIXME: We also quote when the first word of a multi-word name is a
    // generic keyword, matching parser behavior. See webkit.org/b/314837.
    //
    // Note: system-ui is excluded from quoting because the parser always
    // stores it as a CSS_FONT_FAMILY string (not a CSSValueID), even when
    // used as a generic keyword. Since we cannot distinguish the generic
    // keyword from a quoted family name at this point, and the generic
    // keyword is the common case, we leave it unquoted.
    if stringID == .SystemUi {
        return false
    }
    if isGenericFontFamilyKeyword(stringID) {
        return true
    }

    // Leading, trailing, or consecutive spaces are collapsed on re-parse,
    // so names containing them must be quoted to round-trip.
    let count = chars.count
    if count == 0 || chars[0] == 0x20 || chars[count - 1] == 0x20 {
        return true
    }

    var isFirstWord = true
    var hasWord = false
    var wordStart = 0
    var index = 0

    while index <= count {
        if index == count || chars[index] == 0x20 {
            if index == wordStart {
                // Consecutive spaces.
                return true
            }
            let word = chars.extracting(wordStart..<index)
            if !isCSSTokenizerIdentifier(word) {
                return true
            }
            if isInvalidCustomIdentifierWord(word) {
                return true
            }
            if isFirstWord && isGenericFontFamilyWord(word) {
                return true
            }
            hasWord = true
            isFirstWord = false
            wordStart = index + 1
        }
        index += 1
    }

    return !hasWord
}

// MARK: - Swift-Internal Entry Points

internal func cssomSwiftSerializeIdentifier(_ text: borrowing WTF.String) -> WTF.String {
    if text.isEmpty() {
        return cssomEmptyWTFString()
    }
    if text.is8Bit() {
        return serializeIdentifier8(text.span8(), skipStartChecks: false)
    }
    return serializeIdentifier16(text.checkedSpan16(), skipStartChecks: false)
}

internal func cssomSwiftSerializeString(_ text: borrowing WTF.String) -> WTF.String {
    if text.is8Bit() {
        return serializeString8(text.span8())
    }
    return serializeString16(text.checkedSpan16())
}

// MARK: - Internal Swift Helpers

internal func cssomSerializeIdentifier(_ string: borrowing WTF.String, skipStartChecks: Bool = false) -> WTF.String {
    if string.is8Bit() {
        return serializeIdentifier8(string.span8(), skipStartChecks: skipStartChecks)
    }
    return serializeIdentifier16(string.checkedSpan16(), skipStartChecks: skipStartChecks)
}

internal func cssomSerializeString(_ string: borrowing WTF.String) -> WTF.String {
    if string.is8Bit() {
        return serializeString8(string.span8())
    }
    return serializeString16(string.checkedSpan16())
}

@inline(always)
private func identifierNeedsNoEscaping8(_ chars: Span<WTF.Latin1Character>, skipStartChecks: Bool) -> Bool {
    let count = chars.count
    if count == 0 {
        return true
    }
    if !skipStartChecks {
        let first = chars[0].value
        if first >= 0x30 && first <= 0x39 {
            return false
        }
        if first == 0x2D {
            if count == 1 {
                return false
            }
            let second = chars[1].value
            if second >= 0x30 && second <= 0x39 {
                return false
            }
        }
    }
    for index in 0..<count {
        let c = chars[index].value
        if c >= 0x80 || (c >= 0x61 && c <= 0x7A) || (c >= 0x41 && c <= 0x5A) || (c >= 0x30 && c <= 0x39) || c == 0x2D || c == 0x5F {
            continue
        }
        return false
    }
    return true
}

// MARK: - C++ Entry Points

/// Serializes an 8-bit CSS identifier directly into `appendTo`.
/// `appendTo` is the caller's stack-local `StringBuilder`, accessed synchronously with no escape.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `Latin1Character` (`UInt8`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomSerializeIdentifier8(_ appendTo: inout WTF.StringBuilder, _ chars: WebCore.CSSOMLatin1Span, _ skipStartChecks: Bool) {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<WTF.Latin1Character>(_unsafeCxxSpan: chars)
    if identifierNeedsNoEscaping8(span, skipStartChecks: skipStartChecks) {
        for index in span.indices {
            appendTo.append(span[index])
        }
        return
    }
    appendTo.append(serializeIdentifier8(span, skipStartChecks: skipStartChecks))
}

/// Serializes a 16-bit CSS identifier.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `char16_t` (`UInt16`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomSerializeIdentifier16(_ chars: WebCore.CSSOMUTF16Span, _ skipStartChecks: Bool) -> WTF.String {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<UInt16>(_unsafeCxxSpan: chars)
    return serializeIdentifier16(span, skipStartChecks: skipStartChecks)
}

/// Serializes an 8-bit CSS string.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `Latin1Character` (`UInt8`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomSerializeString8(_ chars: WebCore.CSSOMLatin1Span) -> WTF.String {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<WTF.Latin1Character>(_unsafeCxxSpan: chars)
    return serializeString8(span)
}

/// Serializes a 16-bit CSS string.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `char16_t` (`UInt16`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomSerializeString16(_ chars: WebCore.CSSOMUTF16Span) -> WTF.String {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<UInt16>(_unsafeCxxSpan: chars)
    return serializeString16(span)
}

/// Serializes an 8-bit CSS URL token value.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `Latin1Character` (`UInt8`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomSerializeURLTokenValue8(_ chars: WebCore.CSSOMLatin1Span) -> WTF.String {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<UInt8>(_unsafeCxxSpan: WTF.bytesOfLatin1Characters(chars))
    return serializeURLTokenValue8(span)
}

/// Serializes a 16-bit CSS URL token value.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `char16_t` (`UInt16`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomSerializeURLTokenValue16(_ chars: WebCore.CSSOMUTF16Span) -> WTF.String {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<UInt16>(_unsafeCxxSpan: chars)
    return serializeURLTokenValue16(span)
}

/// Reports whether an 8-bit font family name must be quoted.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `Latin1Character` (`UInt8`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomShouldQuoteFontFamily8(_ chars: WebCore.CSSOMLatin1Span, _ stringID: WebCore.CSSValueID) -> Bool {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<UInt8>(_unsafeCxxSpan: WTF.bytesOfLatin1Characters(chars))
    return shouldQuoteFontFamily(span, stringID)
}

/// Reports whether a 16-bit font family name must be quoted.
/// `chars` views the caller's immutable `StringView` buffer for the duration of this synchronous call;
/// nothing mutates it, and its element type is `char16_t` (`UInt16`) with no invalid bit patterns.
/// FIXME: Receive `chars` as a `Span` once an exposed function can (rdar://186723514).
@_expose(Cxx)
public func cssomShouldQuoteFontFamily16(_ chars: WebCore.CSSOMUTF16Span, _ stringID: WebCore.CSSValueID) -> Bool {
    // Safety: chars views the caller's immutable StringView buffer for the duration of this call.
    let span = unsafe Span<UInt16>(_unsafeCxxSpan: chars)
    return shouldQuoteFontFamily(span, stringID)
}
