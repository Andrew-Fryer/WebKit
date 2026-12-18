// Copyright (C) 1999 Lars Knoll (knoll@mpi-hd.mpg.de)
// Copyright (C) 2003-2026 Apple Inc. All rights reserved.
// Copyright (C) 2005, 2006, 2007 Alexey Proskuryakov (ap@nypop.com)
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

internal import WebCore_Private.Core.TextResourceDecoder
internal import pal
// Defines the types the operators in WebCore's headers use.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif
internal import wtf.Core.text.ASCIILiteral

// In WebCore, not WTF's Swift module: B&I's build of WTF's Swift fails once wtf.swift imports one of WTF's own clang
// submodules ("foreign reference type 'WorkQueue' has unreachable definition", "definition of 'PromiseDispatchMode'
// must be imported from module 'wtf.Core.NativePromise'"). TextResourceDecoder and the WebGL Swift use it.
extension WTF.ASCIILiteral {
    /// Creates an ASCII literal from an ASCII string literal, as `"..."_s` does in C++.
    init(_ literal: StaticString) {
        self = WTF.ASCIILiteral.checked(literal)
    }

    private static func checked(_ literal: StaticString) -> WTF.ASCIILiteral {
        precondition(literal.hasPointerRepresentation && literal.isASCII, "ASCIILiteral needs an ASCII string literal")
        // A StaticString with a pointer representation points to its null-terminated literal in the binary.
        return unsafe WTF.ASCIILiteral.fromStaticUTF8Unsafe(literal.utf8Start, literal.utf8CodeUnitCount)
    }
}

#if !canImport(Darwin)
extension ASCIILiteral {
    fileprivate init(_ literal: StaticString) {
        precondition(literal.hasPointerRepresentation && literal.isASCII, "ASCIILiteral needs an ASCII string literal")
        self = unsafe ASCIILiteral.fromStaticUTF8Unsafe(literal.utf8Start, literal.utf8CodeUnitCount)
    }
}
#endif

// MARK: - Decoding

// The encoding's registry answer, which its class keeps private to this file (SWIFT_PRIVATE_FILEID).
extension PAL.TextEncoding {
    fileprivate init(lookup: PAL.TextEncodingLookup) {
        self.init(lookup)
    }

    fileprivate var registryLookup: PAL.TextEncodingLookup {
        lookup()
    }
}

/// TextResourceDecoder::decode's body.
// FIXME: Take a Span once a std::span can cross safely (rdar://186723514).
@_expose(Cxx)
func decodeTextResource(_ decoder: WebCore.TextResourceDecoder, _ data: PAL.TextCodecByteSpan) -> WTF.String {
    // Safety: decode's caller keeps the bytes alive and unchanged for the call; the decoder copies any it keeps.
    let bytes = unsafe Span<UInt8>(_unsafeCxxSpan: data)
    return decoder.decode(chunk: bytes)
}

extension WebCore.TextResourceDecoder {
    /// The decoder's codec ID, made from its encoding on first use with a fresh state.
    @inline(always)
    fileprivate func makeCodecIfNeeded() -> PAL.TextCodecID {
        if m_hasCodecID {
            return m_codecID
        }
        assert(m_encoding.isValid())
        let codecID = m_encoding.registryLookup.codecID
        m_codecID = codecID
        m_hasCodecID = true
        m_codecState = PAL.textCodecInitialDecoderState
        return codecID
    }

    /// Decodes `data` with the decoder's codec, made from its encoding on first use, and continues from the state the
    /// last call left in it.
    @inline(always)
    fileprivate func decodeWithCodec(_ data: Span<UInt8>, _ shouldFlush: Bool, _ stopOnError: Bool) -> WTF.String {
        let codecID = makeCodecIfNeeded()
        if codecID.kind == .ICU {
            return decodeWithICUCodec(data, shouldFlush, stopOnError)
        }
        // The state and the error flag are copied out and back, since a member of the C++ object cannot be passed inout.
        var state = m_codecState
        var sawError = m_sawError
        let result = PAL.decodeWithState(codecID, &state, data, shouldFlush, stopOnError, &sawError)
        m_codecState = state
        m_sawError = sawError
        return result
    }

    /// Decodes the bytes the decoder holds, from `offset`, as `decodeWithCodec` does, where they lie.
    fileprivate func decodeBuffer(_ offset: Int, _ shouldFlush: Bool, _ stopOnError: Bool) -> WTF.String {
        _ = makeCodecIfNeeded()
        return decodeBufferedBytes(offset, shouldFlush, stopOnError)
    }

    /// Forgets the codec and its state: the next decode makes them from the encoding.
    fileprivate func clearCodec() {
        if m_hasCodecID && m_codecID.kind == .ICU {
            clearICUCodec()
        }
        m_hasCodecID = false
    }

    @inline(always)
    fileprivate func decode(chunk data: Span<UInt8>) -> WTF.String {
        if m_checkedForBOM && isBufferEmpty()
            && (m_contentType != .CSS || m_checkedForCSSCharset)
            && ((m_contentType != .HTML && m_contentType != .XML) || m_checkedForHeadCharset)
            && !shouldAutoDetect()
        {
            return decodeWithCodec(data, false, m_contentType == .XML)
        }

        var lengthOfBOM = 0
        if !m_checkedForBOM {
            lengthOfBOM = checkForBOM(data)
            if !m_checkedForBOM {
                m_buffer.append(contentsOf: data)
                return WTF.String(ASCIILiteral(""))
            }
        }

        var charsetCheck = CharsetCheck.skipped

        if m_contentType == .CSS && !m_checkedForCSSCharset {
            charsetCheck = checkForCSSCharset(data)
            if charsetCheck == .needsMoreData {
                return WTF.String(ASCIILiteral(""))
            }
        }

        if (m_contentType == .HTML || m_contentType == .XML) && !m_checkedForHeadCharset {
            charsetCheck = checkForHeadCharset(data)
            if charsetCheck == .needsMoreData {
                return WTF.String(ASCIILiteral(""))
            }
        }

        // Whether the checks took `data` into account as buffered bytes. With an empty buffer, a check that finishes
        // scans `data` where it is and leaves the buffer empty.
        let movedDataToBuffer = charsetCheck != .skipped

        // FIXME: It is wrong to change the encoding downstream after we have already done some decoding.
        if shouldAutoDetect() {
            if m_encoding.registryLookup.isJapanese {
                detectJapaneseEncoding(data) // FIXME: We should use detectTextEncoding() for all languages.
            } else {
                setEncoding(detectEncoding(data), .AutoDetected)
            }
        }

        if isBufferEmpty() {
            // A chunk a charset check read in place is decoded as buffered bytes are.
            let scannedInPlace = movedDataToBuffer && !data.isEmpty
            let stopOnError = m_contentType == .XML && !(scannedInPlace && m_useLenientXMLDecoding)
            return decodeWithCodec(data.extracting(lengthOfBOM...), false, stopOnError)
        }

        if !movedDataToBuffer {
            m_buffer.append(contentsOf: data)
        }

        let result = decodeBuffer(lengthOfBOM, false, m_contentType == .XML && !m_useLenientXMLDecoding)
        m_buffer.clear()
        return result
    }
}

extension WebCore.TextResourceDecoder {
    /// Sets the encoding, noting `source` as where it came from, unless the decoder always decodes UTF-8 or the encoding is not valid.
    @cxx
    @implementation
    public func setEncoding(_ encoding: PAL.TextEncoding, _ source: WebCore.TextResourceDecoder.EncodingSource) {
        if m_alwaysUseUTF8 {
            return
        }

        // In case the encoding didn't exist, we keep the old one (helps some sites specifying invalid encodings).
        if !encoding.isValid() {
            return
        }

        // When encoding comes from meta tag (i.e. it cannot be XML files sent via XHR),
        // treat x-user-defined as windows-1252 (bug 18270).
        let kind = encoding.registryLookup.codecID.kind
        if source == .MetaTag && kind == .UserDefined {
            m_encoding = PAL.TextEncoding(lookup: textEncodingLatin1)
        } else if source == .MetaTag || source == .XMLHeader || source == .CSSCharset {
            // The closest byte-based equivalent of a UTF-16 encoding is UTF-8.
            m_encoding = kind == .UTF16LE || kind == .UTF16BE ? PAL.TextEncoding(lookup: textEncodingUTF8) : encoding
        } else {
            m_encoding = encoding
        }

        clearCodec()
        m_source = source
    }

    /// Whether `charset` names an encoding other than the decoder's current one.
    @cxx
    @implementation
    public func charsetWouldChangeEncoding(_ charset: WTF.String) -> Bool {
        if m_alwaysUseUTF8 {
            return false
        }
        // The same rule as create()'s default encoding: XML is UTF-8, and a name that is not valid is Latin-1.
        let named = PAL.TextEncoding(charset)
        let resolved: PAL.TextEncoding
        if m_contentType == .XML {
            resolved = PAL.TextEncoding(lookup: textEncodingUTF8)
        } else if named.isValid() {
            resolved = named
        } else {
            resolved = PAL.TextEncoding(lookup: textEncodingLatin1)
        }
        return !(resolved == m_encoding)
    }

    /// Decodes the bytes the decoder still holds, ends the codec's state and returns the text.
    @cxx
    @implementation
    public func flush() -> WTF.String {
        // If we can not identify the encoding even after a document is completely
        // loaded, we need to detect the encoding if other conditions for
        // autodetection is satisfied.
        if !isBufferEmpty() && shouldAutoDetect()
            && ((!m_checkedForHeadCharset && (m_contentType == .HTML || m_contentType == .XML))
                || (!m_checkedForCSSCharset && m_contentType == .CSS))
        {
            // The detector reads a copy, since a span of m_buffer cannot outlive the member that makes it.
            let bufferedBytes = m_buffer.copyOfBytes()
            setEncoding(detectEncoding(bufferedBytes.span), .AutoDetected)
        }

        let result = decodeBuffer(0, true, m_contentType == .XML && !m_useLenientXMLDecoding)
        // An empty buffer holds no storage, so skipping its clear only skips the write's dynamic exclusivity check.
        if !isBufferEmpty() {
            m_buffer.clear()
        }
        clearCodec()
        m_checkedForBOM = false // Skip BOM again when re-decoding.
        return result
    }

    // MARK: - Charset checks

    /// We use the encoding detector in two cases.
    ///
    ///   1. Encoding detector is turned ON and no other encoding source is
    ///      available (that is, it's `.Default`).
    ///   2. Encoding detector is turned ON and the encoding is set to
    ///      the encoding of the parent frame, which is also auto-detected.
    ///   Note that condition #2 is NOT satisfied unless parent-child frame
    ///   relationship is compliant to the same-origin policy. If they're from
    ///   different domains, `m_source` would not be set to `.ParentFrame`
    ///   in the first place.
    @inline(always)
    fileprivate func shouldAutoDetect() -> Bool {
        m_usesEncodingDetector
            && (m_source == .Default || (m_source == .ParentFrame && !m_parentFrameAutoDetectedEncoding.isNull()))
    }

    @inline(always)
    fileprivate func checkForBOM(_ data: Span<UInt8>) -> Int {
        // Check for UTF-16 or UTF-8 BOM mark at the beginning, which is a sure sign of a Unicode encoding.
        // We let it override even a user-chosen encoding.
        let maximumBOMLength = 3

        assert(!m_checkedForBOM)

        var lengthOfBOM = 0

        var buffered = (count: 0, first: UInt8(0), second: UInt8(0), third: UInt8(0))
        if !isBufferEmpty() {
            buffered = m_buffer.leadingBytes()
        }
        let c1 = byteForBOM(0, buffered.count, buffered.first, data)
        let c2 = byteForBOM(1, buffered.count, buffered.second, data)
        let c3 = byteForBOM(2, buffered.count, buffered.third, data)

        // Check for the BOM.
        if c1 == 0xEF && c2 == 0xBB && c3 == 0xBF {
            setEncoding(PAL.TextEncoding(lookup: textEncodingUTF8), .AutoDetected)
            lengthOfBOM = 3
        } else if !m_alwaysUseUTF8 {
            if c1 == 0xFF && c2 == 0xFE {
                setEncoding(PAL.TextEncoding(lookup: textEncodingUTF16LE), .AutoDetected)
                lengthOfBOM = 2
            } else if c1 == 0xFE && c2 == 0xFF {
                setEncoding(PAL.TextEncoding(lookup: textEncodingUTF16BE), .AutoDetected)
                lengthOfBOM = 2
            }
        }

        if lengthOfBOM != 0 || buffered.count + data.count >= maximumBOMLength {
            m_checkedForBOM = true
        }

        assert(lengthOfBOM <= maximumBOMLength)
        return lengthOfBOM
    }

    @inline(always)
    fileprivate func checkForCSSCharset(_ data: Span<UInt8>) -> CharsetCheck {
        if m_source != .Default && m_source != .ParentFrame {
            m_checkedForCSSCharset = true
            return .skipped
        }

        // With nothing buffered, the check reads the chunk in place and buffers it only when it needs more.
        let rule: CSSCharsetRule
        if isBufferEmpty() {
            rule = cssCharsetRuleOf(data)
            if case .needsMoreData = rule {
                m_buffer.append(toEmpty: data)
            }
        } else {
            m_buffer.append(contentsOf: data)
            rule = m_buffer.cssCharsetRule()
        }

        switch rule {
        case .needsMoreData:
            return .needsMoreData
        case .declared(let encoding):
            setEncoding(encoding, .CSSCharset)
        case .absent:
            break
        }

        m_checkedForCSSCharset = true
        return .done
    }

    @inline(always)
    fileprivate func checkForHeadCharset(_ data: Span<UInt8>) -> CharsetCheck {
        if m_source != .Default && m_source != .ParentFrame {
            m_checkedForHeadCharset = true
            return .skipped
        }

        // This is not completely efficient, since the function might go
        // through the HTML head several times.

        // With nothing buffered, the check reads the chunk in place and buffers it only when it needs more.
        let scansInPlace = isBufferEmpty()
        if !scansInPlace {
            m_buffer.append(contentsOf: data)
        }

        let isChecked: Bool
        if isCheckingForMetaCharset() {
            // Continue with checking for an HTML meta tag if we were already doing so.
            isChecked = checkForMetaCharset(data)
        } else {
            isChecked = checkForHeadCharsetStart(data, scansInPlace: scansInPlace)
        }

        if scansInPlace && !isChecked {
            m_buffer.append(toEmpty: data)
        }
        return isChecked ? .done : .needsMoreData
    }

    /// Sets the encoding the start of the head declares and returns whether the head check is over.
    @inline(always)
    fileprivate func checkForHeadCharsetStart(_ data: Span<UInt8>, scansInPlace: Bool) -> Bool {
        switch scansInPlace ? headCharsetStartOf(data) : m_buffer.headCharsetStart() {
        case .needsMoreData:
            return false
        case .utf16LittleEndian:
            setEncoding(PAL.TextEncoding(lookup: textEncodingUTF16LE), .AutoDetected)
            return true
        case .utf16BigEndian:
            setEncoding(PAL.TextEncoding(lookup: textEncodingUTF16BE), .AutoDetected)
            return true
        case .other(let declaredEncoding):
            // Continue looking for a charset after this: it may be specified in an HTTP-Equiv meta.
            if let declaredEncoding {
                setEncoding(declaredEncoding, .XMLHeader)
            }
        }

        // The HTTP-EQUIV meta has no effect on XHTML.
        if m_contentType == .XML {
            return true
        }

        return checkForMetaCharset(data)
    }

    fileprivate func detectJapaneseEncoding(_ data: Span<UInt8>) {
        switch KanjiCode.judge(data) {
        case .jis:
            let name = "ISO-2022-JP"
            setEncoding(PAL.TextEncoding(lookup: textEncodingLookup8(name.utf8.span)), .AutoDetected)
        case .euc:
            let name = "EUC-JP"
            setEncoding(PAL.TextEncoding(lookup: textEncodingLookup8(name.utf8.span)), .AutoDetected)
        case .sjis:
            let name = "Shift_JIS"
            setEncoding(PAL.TextEncoding(lookup: textEncodingLookup8(name.utf8.span)), .AutoDetected)
        case .ascii:
            break
        }
    }
}

/// The byte at `index` of the buffered bytes followed by `data`, or zero past the end of both. `buffered` is the
/// buffer's byte at `index`, which counts only when `index` is below `bufferLength`.
@inline(always)
private func byteForBOM(_ index: Int, _ bufferLength: Int, _ buffered: UInt8, _ data: Span<UInt8>) -> UInt8 {
    if index < bufferLength {
        return buffered
    }
    let dataIndex = index - bufferLength
    return dataIndex < data.count ? data[dataIndex] : 0
}

/// How a check for a charset the bytes declare went for a chunk.
private enum CharsetCheck {
    /// The encoding's source rules the check out; it took no bytes into account.
    case skipped
    /// The check took the chunk into account as buffered bytes and needs more of them.
    case needsMoreData
    /// The check took the chunk into account as buffered bytes and is over.
    case done
}

/// What the buffered bytes say of a CSS style sheet's `@charset` rule.
private enum CSSCharsetRule {
    case needsMoreData
    case absent
    case declared(PAL.TextEncoding)
}

/// What the buffered bytes say of an XML declaration at the start of a document's head.
private enum HeadCharsetStart {
    case needsMoreData
    case utf16LittleEndian
    case utf16BigEndian
    /// Not UTF-16 without a byte order mark; `declaredEncoding` is the XML declaration's, when it names one.
    case other(declaredEncoding: PAL.TextEncoding?)
}

// MARK: - Buffered bytes

// FIXME: A const call on a C++ field of a reference type copies the field, so these members read m_buffer through its mutable span.
extension WTF.VectorUInt8 {
    @inline(always)
    fileprivate mutating func countInPlace() -> Int {
        let bytes: MutableSpan<UInt8> = mutableSpan()
        return bytes.count
    }

    fileprivate mutating func append(contentsOf bytes: Span<UInt8>) {
        let oldSize = countInPlace()
        grow(oldSize + bytes.count)
        var destination: MutableSpan<UInt8> = mutableSpan()
        copyBytes(bytes, to: &destination, at: oldSize)
    }

    /// Sets the bytes of an empty vector to `bytes`.
    fileprivate mutating func append(toEmpty bytes: Span<UInt8>) {
        grow(bytes.count)
        var destination: MutableSpan<UInt8> = mutableSpan()
        copyBytes(bytes, to: &destination, at: 0)
    }

    /// The count and the first three bytes, zero where there are fewer.
    fileprivate mutating func leadingBytes() -> (count: Int, first: UInt8, second: UInt8, third: UInt8) {
        let bytes: MutableSpan<UInt8> = mutableSpan()
        let count = bytes.count
        return (count, count > 0 ? bytes[0] : 0, count > 1 ? bytes[1] : 0, count > 2 ? bytes[2] : 0)
    }

    fileprivate mutating func copyOfBytes() -> [UInt8] {
        let bytes: MutableSpan<UInt8> = mutableSpan()
        var copy = [UInt8](repeating: 0, count: bytes.count)
        var destination = copy.mutableSpan
        copyBytes(bytes.span, to: &destination, at: 0)
        return copy
    }

    /// The `@charset` rule at the start of the bytes, which are a style sheet's.
    fileprivate mutating func cssCharsetRule() -> CSSCharsetRule {
        let bytes: MutableSpan<UInt8> = mutableSpan()
        return cssCharsetRuleOf(bytes.span)
    }

    /// What the bytes, at least eight of them, say of an XML declaration at the start of a head.
    fileprivate mutating func headCharsetStart() -> HeadCharsetStart {
        let bytes: MutableSpan<UInt8> = mutableSpan()
        return headCharsetStartOf(bytes.span)
    }
}

/// Copies `source` into the end of `destination`, from `offset`.
// FIXME: (rdar://162375123) Use MutableSpan.update(fromContentsOf:) once it is public.
@inline(always)
private func copyBytes(_ source: Span<UInt8>, to destination: inout MutableSpan<UInt8>, at offset: Int) {
    // One check here lets the loop copy without checking each index.
    precondition(destination.count - offset == source.count)
    for index in offset..<destination.count {
        destination[index] = source[index &- offset]
    }
}

// MARK: - Scanners

private func cssCharsetRuleOf(_ buffered: Span<UInt8>) -> CSSCharsetRule {
    if buffered.count <= 13 { // strlen('@charset "x";') == 13
        return .needsMoreData
    }

    let ruleText = "@charset \""
    let rule = ruleText.utf8.span
    guard buffered.hasPrefix(rule, at: 0) else { return .absent }

    let nameStart = rule.count
    var index = nameStart
    while index < buffered.count && buffered[index] != UInt8(ascii: "\"") {
        index += 1
    }

    if index == buffered.count {
        return .needsMoreData
    }

    let encodingName = buffered.extracting(nameStart..<index)

    index += 1
    if index == buffered.count {
        return .needsMoreData
    }

    if buffered[index] == UInt8(ascii: ";") {
        return .declared(findTextEncoding(encodingName))
    }
    return .absent
}

private func headCharsetStartOf(_ buffered: Span<UInt8>) -> HeadCharsetStart {
    // Is there enough data available to check for XML declaration?
    if buffered.count < 8 {
        return .needsMoreData
    }

    // Handle XML declaration, which can have encoding in it. This encoding is honored even for HTML documents.
    // It is an error for an XML declaration not to be at the start of an XML document, and it is ignored in HTML documents in such case.
    let xmlDeclarationStart = "<?xml"
    if buffered.hasPrefix(xmlDeclarationStart.utf8.span, at: 0) {
        var declarationEnd = 0
        while declarationEnd < buffered.count && buffered[declarationEnd] != UInt8(ascii: ">") {
            declarationEnd += 1
        }
        if declarationEnd == buffered.count {
            return .needsMoreData
        }
        // No need for +1, because we have an extra "?" to lose at the end of XML declaration.
        let declaration = buffered.extracting(0..<declarationEnd)
        guard let (position, length) = findXMLEncoding(in: declaration) else {
            return .other(declaredEncoding: nil)
        }
        return .other(declaredEncoding: findTextEncoding(declaration.extracting(position..<(position + length))))
    }
    let lessThan = UInt8(ascii: "<")
    let questionMark = UInt8(ascii: "?")
    let letterX = UInt8(ascii: "x")
    if buffered[0] == lessThan && buffered[1] == 0 && buffered[2] == questionMark && buffered[3] == 0
        && buffered[4] == letterX && buffered[5] == 0
    {
        return .utf16LittleEndian
    }
    if buffered[0] == 0 && buffered[1] == lessThan && buffered[2] == 0 && buffered[3] == questionMark
        && buffered[4] == 0 && buffered[5] == letterX
    {
        return .utf16BigEndian
    }
    return .other(declaredEncoding: nil)
}

private func findTextEncoding(_ encodingName: Span<UInt8>) -> PAL.TextEncoding {
    PAL.TextEncoding(lookup: textEncodingLookup8(encodingName))
}

// Returns the position of the encoding string.
private func findXMLEncoding(in string: Span<UInt8>) -> (position: Int, length: Int)? {
    guard var position = positionOfEncodingKeyword(in: string) else { return nil }
    position += 8

    // Skip spaces and stray control characters.
    while position < string.count && string[position] <= UInt8(ascii: " ") {
        position += 1
    }

    // Skip equals sign.
    guard position < string.count && string[position] == UInt8(ascii: "=") else { return nil }
    position += 1

    // Skip spaces and stray control characters.
    while position < string.count && string[position] <= UInt8(ascii: " ") {
        position += 1
    }

    // Skip quotation mark.
    guard position < string.count else { return nil }
    let quoteMark = string[position]
    guard quoteMark == UInt8(ascii: "\"") || quoteMark == UInt8(ascii: "'") else { return nil }
    position += 1

    // Find the trailing quotation mark.
    var end = position
    while end < string.count && string[end] != quoteMark {
        end += 1
    }
    guard end < string.count else { return nil }

    return (position, end - position)
}

private func positionOfEncodingKeyword(in string: Span<UInt8>) -> Int? {
    let keywordText = "encoding"
    let keyword = keywordText.utf8.span
    var position = 0
    while position + keyword.count <= string.count {
        if string.hasPrefix(keyword, at: position) {
            return position
        }
        position += 1
    }
    return nil
}

extension Span where Element == UInt8 {
    /// Whether the bytes from `position` start with `prefix`.
    @inline(always)
    fileprivate func hasPrefix(_ prefix: Span<UInt8>, at position: Int) -> Bool {
        for index in prefix.indices where self[position + index] != prefix[index] {
            return false
        }
        return true
    }
}

// MARK: - Japanese encoding detection

// EUC-JP is
//     [0xa1 - 0xfe][0xa1 - 0xfe]
//     0x8e[0xa1 - 0xfe](SS2)
//     0x8f[0xa1 - 0xfe][0xa1 - 0xfe](SS3)
//
// Shift_Jis is
//     [0x81 - 0x9f, 0xe0 - 0xef(0xfe?)][0x40 - 0x7e, 0x80 - 0xfc]
//
// Shift_Jis Hankaku Kana is
//     [0xa1 - 0xdf]

private enum KanjiCode {
    case ascii
    case jis
    case euc
    case sjis

    private static let escape = UInt8(0x1b)

    private static func isKanji(_ code: UInt8) -> Bool {
        (0x81...0x9f).contains(code) || (0xe0...0xfc).contains(code)
    }

    // KanjiCode.judge() is based on judge_jcode() from jvim
    //     http://hp.vector.co.jp/authors/VA003457/vim/
    //
    // Special Thanks to Kenichi Tsuchida
    static func judge(_ string: Span<UInt8>) -> KanjiCode {
        var code = KanjiCode.ascii
        var followsKanaMoji = false // Kana Moji
        var eucKanaCount = 0 // EUC Kana
        var sjis = 0
        var euc = 0

        var index = 0
        while index < string.count {
            let current = string[index]
            if current == escape && string.count - index >= 3 {
                let first = string[index + 1]
                let second = string[index + 2]
                if (first == UInt8(ascii: "$") && (second == UInt8(ascii: "B") || second == UInt8(ascii: "@")))
                    || (first == UInt8(ascii: "(") && (second == UInt8(ascii: "B") || second == UInt8(ascii: "J")))
                {
                    return .jis
                }
                if (first == UInt8(ascii: "(") || first == UInt8(ascii: ")")) && second == UInt8(ascii: "I") {
                    code = .jis
                    index += 3
                } else {
                    index += 1
                }
                followsKanaMoji = false
                eucKanaCount = 0
                continue
            }

            if current < 0x20 {
                followsKanaMoji = false
                eucKanaCount = 0
                // ?? check kudokuten ?? && ?? hiragana ??
                if index >= 2 {
                    let beforePrevious = string[index - 2]
                    let previous = string[index - 1]
                    if beforePrevious == 0x81 && (0x41...0x49).contains(previous) {
                        code = .sjis
                        sjis += 100 // kudokuten
                    } else if beforePrevious == 0xa1 && (0xa2...0xaa).contains(previous) {
                        code = .euc
                        euc += 100 // kudokuten
                    } else if beforePrevious == 0x82 && previous >= 0xa0 {
                        sjis += 40 // hiragana
                    } else if beforePrevious == 0xa4 && previous >= 0xa0 {
                        euc += 40 // hiragana
                    }
                }
                index += 1
                continue
            }

            let hasNext = index + 1 < string.count
            let next = hasNext ? string[index + 1] : 0

            // ?? check hiragana or katana ??
            if current == 0x82 && next >= 0xa0 {
                sjis += 1 // hiragana
            } else if current == 0x83 && (0x40...0x9f).contains(next) {
                sjis += 1 // katakana
            } else if current == 0xa4 && next >= 0xa0 {
                euc += 1 // hiragana
            } else if current == 0xa5 && next >= 0xa0 {
                euc += 1 // katakana
            }

            if followsKanaMoji {
                let previous = string[index - 1]
                if (0x40...0xa0).contains(current) && isKanji(previous) {
                    return .sjis
                }
                if (0x81...0x9f).contains(previous)
                    && ((0x40..<0x7e).contains(current) || (0x7f...0xfc).contains(current))
                {
                    return .sjis
                }
                if (0xfd...0xfe).contains(current) && (0xa1...0xfe).contains(previous) {
                    return .euc
                }
                if (0xfd...0xfe).contains(previous) && (0xa1...0xfe).contains(current) {
                    return .euc
                }
                if (current < 0xa0 || 0xdf < current) && previous == 0x8e {
                    return .sjis
                }
                if current <= 0x7f {
                    return .sjis
                }
                if (0xa1...0xa6).contains(current) {
                    euc += 1 // sjis hankaku kana kigo
                } else if (0xa1...0xdf).contains(current) {
                    // sjis hankaku kana
                } else if (0xa1...0xfe).contains(current) {
                    euc += 1
                } else if current == 0x8e {
                    euc += 1
                }
                followsKanaMoji = false
                eucKanaCount = 0
            } else if current == 0x8e {
                if (0xa1...0xdf).contains(next) {
                    // EUC KANA or SJIS KANJI
                    if eucKanaCount == 1 {
                        euc += 100
                    }
                    eucKanaCount += 1
                    index += 1
                } else if hasNext {
                    // SJIS only
                    return .sjis
                }
            } else if (0x81...0x9f).contains(current) {
                // SJIS only
                code = .sjis
                if (0x40...0x7e).contains(next) || (0x80...0xfc).contains(next) {
                    return code
                }
            } else if (0xfd...0xfe).contains(current) {
                // EUC only
                code = .euc
                if (0xa1...0xfe).contains(next) {
                    return code
                }
            } else if current > 0x7f {
                followsKanaMoji = true
                eucKanaCount = 0
            }
            index += 1
        }

        if code == .ascii {
            if sjis > euc {
                code = .sjis
            } else if sjis < euc {
                code = .euc
            }
        }
        return code
    }
}
