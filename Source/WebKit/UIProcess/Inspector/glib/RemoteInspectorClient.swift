// Copyright (C) 2017 Igalia S.L.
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
// THIS SOFTWARE IS PROVIDED BY APPLE COMPUTER, INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE COMPUTER, INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_REMOTE_INSPECTOR

internal import WebKit_Internal
internal import wtf

private let base64Alphabet: [UInt8] = [
    0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x50,
    0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66,
    0x67, 0x68, 0x69, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76,
    0x77, 0x78, 0x79, 0x7A, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x2B, 0x2F,
]

private let backendCommandsDataURLPrefix = Array("data:text/javascript;base64,".utf8)
private let noTargetsFoundHTML = Array("<p>No targets found</p>".utf8)
private let tableOpenHTML = Array("<table>".utf8)
private let tableCloseHTML = Array("</table>".utf8)
private let targetRowStartHTML = Array("<tbody><tr><td class=\"data\"><div class=\"targetname\">".utf8)
private let targetURLStartHTML = Array("</div><div class=\"targeturl\">".utf8)
private let targetInputStartHTML = Array(
    "</div></td><td class=\"input\"><input type=\"button\" value=\"Inspect\" onclick=".utf8
)
private let uiOnclickPrefixHTML = Array("\"window.webkit.messageHandlers.inspector.postMessage(".utf8)
private let escapedSingleQuoteHTML = Array("\\'".utf8)
private let escapedSingleQuoteEndHTML = Array("\\')\"".utf8)
private let singleQuoteEndHTML = Array("')\"".utf8)
private let httpOnclickPrefixHTML = Array(
    "\"window.open('Main.html?ws=' + window.location.host + '/socket/".utf8
)
private let httpOnclickSuffixHTML = Array(
    "', '_blank', 'location=no,menubar=no,status=no,toolbar=no');\"".utf8
)
private let targetRowEndHTML = Array("></td></tr></tbody>".utf8)
private let targetListPagePrefixString =
    "<html><head><title>Remote inspector</title>"
    + "<meta http-equiv=\"Content-Type\" content=\"text/html; charset=utf-8\" />"
    + "<style>"
    + "  h1 { color: #babdb6; text-shadow: 0 1px 0 white; margin-bottom: 0; }"
    + "  html { font-family: -webkit-system-font; font-size: 11pt; color: #2e3436; padding: 20px 20px 0 20px; background-color: #f6f6f4; "
    + "         background-image: -webkit-gradient(linear, left top, left bottom, color-stop(0, #eeeeec), color-stop(1, #f6f6f4));"
    + "         background-size: 100% 5em; background-repeat: no-repeat; }"
    + "  table { width: 100%; border-collapse: collapse; }"
    + "  table, td { border: 1px solid #d3d7cf; border-left: none; border-right: none; }"
    + "  p { margin-bottom: 30px; }"
    + "  td { padding: 15px; }"
    + "  td.data { width: 200px; }"
    + "  .targetname { font-weight: bold; }"
    + "  .targeturl { color: #babdb6; }"
    + "  td.input { width: 64px; }"
    + "  input { width: 100%; padding: 8px; }"
    + "</style>"
    + "</head><body><h1>Inspectable targets</h1>"
    + "<div id='targetlist'>"
private let targetListPagePrefixHTML = Array(targetListPagePrefixString.utf8)
private let targetListPageSuffixHTML = Array("</div></body></html>".utf8)

private let debuggableTypeJavaScript: UInt8 = 1
private let debuggableTypeServiceWorker: UInt8 = 3
private let debuggableTypeWebPage: UInt8 = 4

private struct RemoteTarget {
    let id: UInt64
    let typeUTF8: [UInt8]
    let nameUTF8: [UInt8]
    let rowPrefixUTF8: [UInt8]
    let idDecimalUTF8: [UInt8]
    let isASCII: Bool
}

private struct ConnectionTargets {
    let connectionIDDecimalUTF8: [UInt8]
    let targets: [RemoteTarget]
    let estimatedByteCount: Int
    let isASCII: Bool
}

private func utf8Bytes(from string: WTF.String) -> (bytes: [UInt8], isASCII: Bool) {
    if string.isEmpty() {
        return ([], true)
    }

    if string.is8Bit() {
        let chars: Span<WTF.Latin1Character> = string.span8()
        var bytes: [UInt8] = []
        bytes.reserveCapacity(chars.count)
        var isASCII = true
        for index in chars.indices {
            let value = chars[index].value
            if value < 0x80 {
                bytes.append(value)
            } else {
                isASCII = false
                bytes.append(0xC0 | (value >> 6))
                bytes.append(0x80 | (value & 0x3F))
            }
        }
        return (bytes, isASCII)
    }

    let utf8 = Array(string.description.utf8)
    return (utf8, false)
}

private func wtfString(fromUTF8Bytes bytes: [UInt8], isASCII: Bool) -> WTF.String {
    if bytes.isEmpty {
        return WTF.String(utf16Units: [])
    }
    if isASCII {
        return WTF.String(WTF.latin1CharactersOfBytes(bytes.span))
    }
    let decoded = Swift.String(decoding: bytes, as: Unicode.UTF8.self)
    return WTF.String(utf16Units: Array(decoded.utf16))
}

private func appendDecimal(_ value: UInt64, to output: inout [UInt8]) {
    if value < 10 {
        output.append(0x30 + UInt8(value))
        return
    }

    var digits: InlineArray<20, UInt8> = .init(repeating: 0)
    var count = 0
    var remaining = value
    while remaining > 0 {
        digits[count] = 0x30 + UInt8(remaining % 10)
        remaining /= 10
        count += 1
    }

    var index = count
    while index > 0 {
        index -= 1
        output.append(digits[index])
    }
}

private func equalsASCIILiteral(_ string: WTF.String, _ literal: [UInt8]) -> Bool {
    guard Int(string.length()) == literal.count else {
        return false
    }

    if string.is8Bit() {
        let chars: Span<WTF.Latin1Character> = string.span8()
        for index in 0..<literal.count where chars[index].value != literal[index] {
            return false
        }
        return true
    }

    let chars: Span<UInt16> = string.checkedSpan16()
    for index in 0..<literal.count where chars[index] != UInt16(literal[index]) {
        return false
    }
    return true
}

private let targetTypeJavaScript = Array("JavaScript".utf8)
private let targetTypeServiceWorker = Array("ServiceWorker".utf8)
private let targetTypeWebPage = Array("WebPage".utf8)

@_expose(Cxx)
@used
func remoteInspectorIsSupportedTargetType(_ type: consuming WTF.String) -> Bool {
    equalsASCIILiteral(type, targetTypeJavaScript)
        || equalsASCIILiteral(type, targetTypeServiceWorker)
        || equalsASCIILiteral(type, targetTypeWebPage)
}

@_expose(Cxx)
@used
func remoteInspectorDebuggableTypeForTarget(_ type: consuming WTF.String) -> UInt8 {
    if equalsASCIILiteral(type, targetTypeJavaScript) {
        return debuggableTypeJavaScript
    }
    if equalsASCIILiteral(type, targetTypeServiceWorker) {
        return debuggableTypeServiceWorker
    }
    if equalsASCIILiteral(type, targetTypeWebPage) {
        return debuggableTypeWebPage
    }
    preconditionFailure("Unsupported remote inspector target type")
}

@_expose(Cxx)
@used
func remoteInspectorFormatBackendCommandsURL(_ backendCommands: consuming WTF.String) -> WTF.String {
    if backendCommands.isEmpty() {
        return WTF.String()
    }
    guard backendCommands.is8Bit() else {
        return WTF.String()
    }

    let input: Span<WTF.Latin1Character> = backendCommands.span8()
    let inputCount = input.count
    let encodedCount = ((inputCount + 2) / 3) * 4

    var output: [UInt8] = []
    output.reserveCapacity(backendCommandsDataURLPrefix.count + encodedCount)
    output.append(contentsOf: backendCommandsDataURLPrefix)

    var index = 0
    while index + 3 <= inputCount {
        let b0 = input[index].value
        let b1 = input[index + 1].value
        let b2 = input[index + 2].value
        output.append(base64Alphabet[Int(b0 >> 2)])
        output.append(base64Alphabet[Int(((b0 & 0x03) << 4) | (b1 >> 4))])
        output.append(base64Alphabet[Int(((b1 & 0x0F) << 2) | (b2 >> 6))])
        output.append(base64Alphabet[Int(b2 & 0x3F)])
        index += 3
    }

    let remaining = inputCount - index
    if remaining == 1 {
        let b0 = input[index].value
        output.append(base64Alphabet[Int(b0 >> 2)])
        output.append(base64Alphabet[Int((b0 & 0x03) << 4)])
        output.append(0x3D)
        output.append(0x3D)
    } else if remaining == 2 {
        let b0 = input[index].value
        let b1 = input[index + 1].value
        output.append(base64Alphabet[Int(b0 >> 2)])
        output.append(base64Alphabet[Int(((b0 & 0x03) << 4) | (b1 >> 4))])
        output.append(base64Alphabet[Int((b1 & 0x0F) << 2)])
        output.append(0x3D)
    }

    return WTF.String(WTF.latin1CharactersOfBytes(output.span))
}

@_expose(Cxx)
final class RemoteInspectorClientSwiftState {
    private var targetsByConnection: [UInt64: ConnectionTargets] = [:]
    private var pendingConnectionID: UInt64 = 0
    private var pendingTargets: [RemoteTarget] = []
    private var pendingEstimatedBytes = 0
    private var pendingIsASCII = true
    private var scratchBuffer: [UInt8] = []
    private var cachedHTTPPage: WTF.String?
    private var cachedUIPage: WTF.String?
    private var cachedHTTPList: WTF.String?
    private var cachedUIList: WTF.String?
    private var cachedUIEscapedList: WTF.String?

    @used
    init() {}

    private func invalidateRenderCache() {
        cachedHTTPPage = nil
        cachedUIPage = nil
        cachedHTTPList = nil
        cachedUIList = nil
        cachedUIEscapedList = nil
    }

    @used
    func clearTargets() {
        targetsByConnection.removeAll(keepingCapacity: true)
        pendingTargets.removeAll(keepingCapacity: true)
        invalidateRenderCache()
    }

    @used
    func beginTargetListUpdate(_ connectionID: UInt64, _ expectedCount: UInt32) {
        pendingConnectionID = connectionID
        pendingTargets.removeAll(keepingCapacity: true)
        pendingTargets.reserveCapacity(Int(expectedCount))
        pendingEstimatedBytes = 0
        pendingIsASCII = true
    }

    @used
    func appendTarget(
        _ connectionID: UInt64,
        _ id: UInt64,
        _ type: WTF.String,
        _ name: WTF.String,
        _ url: WTF.String
    ) {
        precondition(connectionID == pendingConnectionID)
        let typeData = utf8Bytes(from: type)
        let nameData = utf8Bytes(from: name)
        let urlData = utf8Bytes(from: url)
        let targetIsASCII = typeData.isASCII && nameData.isASCII && urlData.isASCII
        if !targetIsASCII {
            pendingIsASCII = false
        }

        var rowPrefix: [UInt8] = []
        rowPrefix.reserveCapacity(
            targetRowStartHTML.count + nameData.bytes.count + targetURLStartHTML.count + urlData.bytes.count
                + targetInputStartHTML.count
        )
        rowPrefix.append(contentsOf: targetRowStartHTML)
        rowPrefix.append(contentsOf: nameData.bytes)
        rowPrefix.append(contentsOf: targetURLStartHTML)
        rowPrefix.append(contentsOf: urlData.bytes)
        rowPrefix.append(contentsOf: targetInputStartHTML)

        var idDecimal: [UInt8] = []
        idDecimal.reserveCapacity(20)
        appendDecimal(id, to: &idDecimal)

        pendingEstimatedBytes += rowPrefix.count + idDecimal.count + typeData.bytes.count + 160
        pendingTargets.append(
            RemoteTarget(
                id: id,
                typeUTF8: typeData.bytes,
                nameUTF8: nameData.bytes,
                rowPrefixUTF8: rowPrefix,
                idDecimalUTF8: idDecimal,
                isASCII: targetIsASCII
            )
        )
    }

    @used
    func commitTargetList(_ connectionID: UInt64) {
        precondition(connectionID == pendingConnectionID)
        var connectionIDDecimal: [UInt8] = []
        connectionIDDecimal.reserveCapacity(20)
        appendDecimal(connectionID, to: &connectionIDDecimal)

        targetsByConnection[connectionID] = ConnectionTargets(
            connectionIDDecimalUTF8: connectionIDDecimal,
            targets: pendingTargets,
            estimatedByteCount: pendingEstimatedBytes + pendingTargets.count * connectionIDDecimal.count,
            isASCII: pendingIsASCII
        )
        pendingTargets.removeAll(keepingCapacity: true)
        invalidateRenderCache()
    }

    @used
    func findTargetName(
        _ connectionID: UInt64,
        _ targetID: UInt64,
        _ outName: inout WTF.String
    ) -> Bool {
        guard let connection = targetsByConnection[connectionID] else {
            return false
        }
        for target in connection.targets where target.id == targetID {
            outName = wtfString(fromUTF8Bytes: target.nameUTF8, isASCII: target.isASCII)
            return true
        }
        return false
    }

    @used
    func renderTargetListHTML(_ isHTTP: Bool, _ escapeSingleQuote: Bool) -> WTF.String {
        if isHTTP {
            if let cached = cachedHTTPList {
                return cached
            }
        } else if escapeSingleQuote {
            if let cached = cachedUIEscapedList {
                return cached
            }
        } else if let cached = cachedUIList {
            return cached
        }

        scratchBuffer.removeAll(keepingCapacity: true)
        let isASCII = appendTargetListBytes(
            to: &scratchBuffer,
            isHTTP: isHTTP,
            escapeSingleQuote: escapeSingleQuote
        )
        let result = wtfString(fromUTF8Bytes: scratchBuffer, isASCII: isASCII)
        if isHTTP {
            cachedHTTPList = result
        } else if escapeSingleQuote {
            cachedUIEscapedList = result
        } else {
            cachedUIList = result
        }
        return result
    }

    @used
    func renderTargetListPageHTML(_ isHTTP: Bool) -> WTF.String {
        if isHTTP {
            if let cached = cachedHTTPPage {
                return cached
            }
        } else if let cached = cachedUIPage {
            return cached
        }

        scratchBuffer.removeAll(keepingCapacity: true)
        scratchBuffer.reserveCapacity(
            targetListPagePrefixHTML.count + targetListPageSuffixHTML.count + estimatedTargetListByteCount()
        )
        scratchBuffer.append(contentsOf: targetListPagePrefixHTML)
        let isASCII = appendTargetListBytes(to: &scratchBuffer, isHTTP: isHTTP, escapeSingleQuote: false)
        scratchBuffer.append(contentsOf: targetListPageSuffixHTML)
        let result = wtfString(fromUTF8Bytes: scratchBuffer, isASCII: isASCII)
        if isHTTP {
            cachedHTTPPage = result
        } else {
            cachedUIPage = result
        }
        return result
    }

    private func estimatedTargetListByteCount() -> Int {
        if targetsByConnection.isEmpty {
            return noTargetsFoundHTML.count
        }
        var totalBytes = tableOpenHTML.count + tableCloseHTML.count
        for connection in targetsByConnection.values {
            totalBytes += connection.estimatedByteCount
        }
        return totalBytes
    }

    private func appendTargetListBytes(
        to output: inout [UInt8],
        isHTTP: Bool,
        escapeSingleQuote: Bool
    ) -> Bool {
        if targetsByConnection.isEmpty {
            output.append(contentsOf: noTargetsFoundHTML)
            return true
        }

        if output.isEmpty {
            output.reserveCapacity(estimatedTargetListByteCount())
        }

        var isASCII = true
        let rowEnd = targetRowEndHTML
        let httpPrefix = httpOnclickPrefixHTML
        let httpSuffix = httpOnclickSuffixHTML
        let uiPrefix = uiOnclickPrefixHTML
        let escapedQuote = escapedSingleQuoteHTML
        let escapedQuoteEnd = escapedSingleQuoteEndHTML
        let quoteEnd = singleQuoteEndHTML

        output.append(contentsOf: tableOpenHTML)

        for connection in targetsByConnection.values {
            if !connection.isASCII {
                isASCII = false
            }
            let connectionIDBytes = connection.connectionIDDecimalUTF8
            for target in connection.targets {
                output.append(contentsOf: target.rowPrefixUTF8)

                if isHTTP {
                    output.append(contentsOf: httpPrefix)
                    output.append(contentsOf: connectionIDBytes)
                    output.append(0x2F)
                    output.append(contentsOf: target.idDecimalUTF8)
                    output.append(0x2F)
                    output.append(contentsOf: target.typeUTF8)
                    output.append(contentsOf: httpSuffix)
                } else {
                    output.append(contentsOf: uiPrefix)
                    if escapeSingleQuote {
                        output.append(contentsOf: escapedQuote)
                    } else {
                        output.append(0x27)
                    }
                    output.append(contentsOf: connectionIDBytes)
                    output.append(0x3A)
                    output.append(contentsOf: target.idDecimalUTF8)
                    output.append(0x3A)
                    output.append(contentsOf: target.typeUTF8)
                    if escapeSingleQuote {
                        output.append(contentsOf: escapedQuoteEnd)
                    } else {
                        output.append(contentsOf: quoteEnd)
                    }
                }

                output.append(contentsOf: rowEnd)
            }
        }

        output.append(contentsOf: tableCloseHTML)
        return isASCII
    }
}

#endif
