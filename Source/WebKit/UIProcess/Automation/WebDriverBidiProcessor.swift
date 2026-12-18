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

#if ENABLE_WEBDRIVER_BIDI

internal import WebKit_Internal
internal import wtf

private let maxSafeInteger = 9_007_199_254_740_991.0

private func jsonIntegerValue(_ value: WTF.JSONImpl.Value, minimum: Double, maximum: Double) -> Double? {
    let type = value.type()
    guard type == .Double || type == .Integer else {
        return nil
    }

    var number = 0.0
    guard value.asDouble(&number), number.rounded(.towardZero) == number, number >= minimum, number <= maximum else {
        return nil
    }

    return number
}

private func asciiString(_ literal: Swift.String) -> WTF.String {
    WTF.String(WTF.latin1CharactersOfBytes(literal.utf8.span))
}

private func isUnicodeCompatibleASCIIWhitespace(_ unit: UInt16) -> Bool {
    unit == 0x20 || (unit >= 0x09 && unit <= 0x0D)
}

private func parseSignedInt32<T: UnsignedInteger>(
    count: Int,
    start: Int,
    end: Int,
    at: (Int) -> T
) -> Int32? {
    var index = start
    while index < end && isUnicodeCompatibleASCIIWhitespace(UInt16(at(index))) {
        index += 1
    }

    var isNegative = false
    if index < end {
        let ch = UInt16(at(index))
        if ch == 0x2D {
            isNegative = true
            index += 1
        } else if ch == 0x2B {
            index += 1
        }
    }

    guard index < end else {
        return nil
    }
    let firstDigit = UInt16(at(index))
    guard firstDigit >= 0x30 && firstDigit <= 0x39 else {
        return nil
    }

    var value: Int32 = 0
    while index < end {
        let ch = UInt16(at(index))
        guard ch >= 0x30 && ch <= 0x39 else {
            break
        }
        let digit = Int32(ch - 0x30)
        let (product, multiplyOverflow) = value.multipliedReportingOverflow(by: 10)
        if multiplyOverflow {
            return nil
        }

        let (nextValue, addOverflow) =
            isNegative
            ? product.subtractingReportingOverflow(digit)
            : product.addingReportingOverflow(digit)
        if addOverflow {
            return nil
        }

        value = nextValue
        index += 1
    }

    while index < end && isUnicodeCompatibleASCIIWhitespace(UInt16(at(index))) {
        index += 1
    }

    return index == end ? value : nil
}

// BackendDispatcher writes a response's "id" member last, so it can be found even when the rest
// of the response can't be parsed.
private func commandIDForUnparsableResponse(_ message: borrowing WTF.String) -> Int32? {
    let count = Int(message.length())
    guard count > 6 else {
        return nil
    }

    if message.is8Bit() {
        let chars: Span<WTF.Latin1Character> = message.span8()
        guard chars[count - 1].value == 0x7D else {
            return nil
        }
        var searchStart = count - 7
        while searchStart >= 0 {
            if chars[searchStart].value == 0x2C
                && chars[searchStart + 1].value == 0x22
                && chars[searchStart + 2].value == 0x69
                && chars[searchStart + 3].value == 0x64
                && chars[searchStart + 4].value == 0x22
                && chars[searchStart + 5].value == 0x3A
            {
                return parseSignedInt32(count: count, start: searchStart + 6, end: count - 1) { chars[$0].value }
            }
            searchStart -= 1
        }
        return nil
    }

    let chars: Span<UInt16> = message.checkedSpan16()
    guard chars[count - 1] == 0x7D else {
        return nil
    }
    var searchStart = count - 7
    while searchStart >= 0 {
        if chars[searchStart] == 0x2C
            && chars[searchStart + 1] == 0x22
            && chars[searchStart + 2] == 0x69
            && chars[searchStart + 3] == 0x64
            && chars[searchStart + 4] == 0x22
            && chars[searchStart + 5] == 0x3A
        {
            return parseSignedInt32(count: count, start: searchStart + 6, end: count - 1) { chars[$0] }
        }
        searchStart -= 1
    }
    return nil
}

private func equalsASCII(_ chars: Span<WTF.Latin1Character>, count: Int, _ literal: Swift.String) -> Bool {
    let bytes: Span<UInt8> = literal.utf8.span
    guard count == bytes.count else {
        return false
    }
    for i in 0..<count where chars[i].value != bytes[i] {
        return false
    }
    return true
}

private func equalsASCII(_ string: WTF.String, _ literal: Swift.String) -> Bool {
    let bytes: Span<UInt8> = literal.utf8.span
    let count = Int(string.length())
    guard count == bytes.count else {
        return false
    }
    if string.is8Bit() {
        let chars: Span<WTF.Latin1Character> = string.span8()
        for i in 0..<count where chars[i].value != bytes[i] {
            return false
        }
        return true
    }
    let chars: Span<UInt16> = string.checkedSpan16()
    for i in 0..<count where chars[i] != UInt16(bytes[i]) {
        return false
    }
    return true
}

private func bidiErrorCodeFromJSONRPC(_ errorCode: Int32) -> Swift.String? {
    // These error codes are specified in JSON-RPC 2.0, Section 5.1.
    switch errorCode {
    case -32700, -32600, -32603:
        return "unknown error"
    case -32601:
        return "unknown command"
    case -32602:
        return "invalid argument"
    default:
        return nil
    }
}

private func toBidiErrorCode(chars: Span<WTF.Latin1Character>, count: Int) -> Swift.String {
    switch count {
    case 7:
        if equalsASCII(chars, count: count, "Timeout") { return "timeout" }
    case 12:
        if equalsASCII(chars, count: count, "NodeNotFound") { return "no such node" }
        if equalsASCII(chars, count: count, "NoSuchHandle") { return "no such handle" }
        if equalsASCII(chars, count: count, "NoSuchScript") { return "no such script" }
    case 13:
        if equalsASCII(chars, count: count, "InternalError") { return "unknown error" }
        if equalsASCII(chars, count: count, "FrameNotFound") { return "no such frame" }
    case 14:
        if equalsASCII(chars, count: count, "WindowNotFound") { return "no such frame" }
        if equalsASCII(chars, count: count, "NotImplemented") { return "unsupported operation" }
    case 15:
        if equalsASCII(chars, count: count, "JavaScriptError") { return "javascript error" }
        if equalsASCII(chars, count: count, "InvalidSelector") { return "invalid selector" }
        if equalsASCII(chars, count: count, "ScreenshotError") { return "unable to capture screen" }
        if equalsASCII(chars, count: count, "NoSuchExtension") { return "no such web extension" }
    case 16:
        if equalsASCII(chars, count: count, "MissingParameter") { return "invalid argument" }
        if equalsASCII(chars, count: count, "InvalidParameter") { return "invalid argument" }
    case 17:
        if equalsASCII(chars, count: count, "JavaScriptTimeout") { return "script timeout" }
        if equalsASCII(chars, count: count, "NoSuchUserContext") { return "no such user context" }
        if equalsASCII(chars, count: count, "UnableToSetCookie") { return "unable to set cookie" }
        if equalsASCII(chars, count: count, "TargetOutOfBounds") { return "move target out of bounds" }
    case 18:
        if equalsASCII(chars, count: count, "NoJavaScriptDialog") { return "no such alert" }
        if equalsASCII(chars, count: count, "NoSuchHistoryEntry") { return "no such history entry" }
        if equalsASCII(chars, count: count, "NodeIsNotAnElement") { return "no such element" }
    case 19:
        if equalsASCII(chars, count: count, "InvalidElementState") { return "invalid element state" }
        if equalsASCII(chars, count: count, "UnexpectedAlertOpen") { return "unexpected alert open" }
    case 20:
        if equalsASCII(chars, count: count, "ElementNotSelectable") { return "element not selectable" }
        if equalsASCII(chars, count: count, "UnableToSetFileInput") { return "unable to set file input" }
    case 21:
        if equalsASCII(chars, count: count, "InvalidNodeIdentifier") { return "no such element" }
        if equalsASCII(chars, count: count, "UnableToLoadExtension") { return "unable to load extension" }
    case 22:
        if equalsASCII(chars, count: count, "ElementNotInteractable") { return "element not interactable" }
        if equalsASCII(chars, count: count, "NoSuchStoragePartition") { return "no such storage partition" }
    case 23:
        if equalsASCII(chars, count: count, "UnableToUnloadExtension") { return "unable to unload extension" }
    case 30:
        if equalsASCII(chars, count: count, "UnderspecifiedStoragePartition") { return "underspecified storage partition" }
    default:
        break
    }
    return "unknown error"
}

// Translate internal error messages that come from the inspector protocol payload.
// See the list of allowed bidi errors in https://w3c.github.io/webdriver-bidi/#errors
private func toBidiErrorCode(errorCode: Int32, inspectorInternalMessage: Swift.String) -> Swift.String {
    if let mapped = bidiErrorCodeFromJSONRPC(errorCode) {
        return mapped
    }

    switch inspectorInternalMessage {
    case "InternalError":
        return "unknown error"
    case "Timeout":
        return "timeout"
    case "JavaScriptError":
        return "javascript error"
    case "JavaScriptTimeout":
        return "script timeout"
    case "WindowNotFound", "FrameNotFound":
        return "no such frame"
    case "NodeNotFound":
        return "no such node"
    case "InvalidNodeIdentifier", "NodeIsNotAnElement":
        return "no such element"
    case "InvalidElementState":
        return "invalid element state"
    case "NoJavaScriptDialog":
        return "no such alert"
    case "NotImplemented":
        return "unsupported operation"
    case "MissingParameter", "InvalidParameter":
        return "invalid argument"
    case "InvalidSelector":
        return "invalid selector"
    case "ElementNotInteractable":
        return "element not interactable"
    case "ElementNotSelectable":
        return "element not selectable"
    case "ScreenshotError":
        return "unable to capture screen"
    case "UnexpectedAlertOpen":
        return "unexpected alert open"
    case "TargetOutOfBounds":
        return "move target out of bounds"
    case "UnableToLoadExtension":
        return "unable to load extension"
    case "UnableToUnloadExtension":
        return "unable to unload extension"
    case "NoSuchExtension":
        return "no such web extension"
    case "NoSuchUserContext":
        return "no such user context"
    case "NoSuchScript":
        return "no such script"
    case "NoSuchHistoryEntry":
        return "no such history entry"
    case "NoSuchStoragePartition":
        return "no such storage partition"
    case "UnderspecifiedStoragePartition":
        return "underspecified storage partition"
    case "UnableToSetCookie":
        return "unable to set cookie"
    case "UnableToSetFileInput":
        return "unable to set file input"
    case "NoSuchHandle":
        return "no such handle"
    default:
        return "unknown error"
    }
}

private func jsonObjectInteger(_ object: WTF.JSONImpl.Object, key: WTF.String) -> Int32? {
    guard let value = object.getValue(key).get() else {
        return nil
    }
    var integer: Int32 = 0
    return value.asInteger(&integer) ? integer : nil
}

@_expose(Cxx)
@used
func bidiProcessorIntegerValue(
    _ type: WTF.JSONImpl.Value.`Type`,
    _ hasNumber: Bool,
    _ number: Double,
    _ minimum: Double,
    _ maximum: Double,
    _ result: inout Double
) -> Bool {
    guard type == .Double || type == .Integer, hasNumber else {
        return false
    }
    guard number.rounded(.towardZero) == number, number >= minimum, number <= maximum else {
        return false
    }

    result = number
    return true
}

@_expose(Cxx)
@used
func bidiProcessorParseRemoteReference(
    _ sharedIDValue: WTF.JSONImpl.Value?,
    _ handleValue: WTF.JSONImpl.Value?
) -> WebKit.BidiProcessorRemoteReference {
    var sharedID = WTF.String()
    if let sharedIDValue, !sharedIDValue.asString(&sharedID) {
        return WebKit.BidiProcessorRemoteReference()
    }

    var handle = WTF.String()
    if let handleValue, !handleValue.asString(&handle) {
        return WebKit.BidiProcessorRemoteReference()
    }

    var result = WebKit.BidiProcessorRemoteReference()
    result.sharedId = sharedID
    result.handle = handle
    return result
}

@_expose(Cxx)
@used
func bidiProcessorValidateSerializationOptions(
    _ maxDomDepthValue: WTF.JSONImpl.Value?,
    _ maxObjectDepthValue: WTF.JSONImpl.Value?,
    _ includeShadowTreeValue: WTF.JSONImpl.Value?
) -> WTF.String {
    if let maxDomDepthValue, !maxDomDepthValue.isNull(),
        jsonIntegerValue(maxDomDepthValue, minimum: 0, maximum: maxSafeInteger) == nil
    {
        return asciiString("serializationOptions.maxDomDepth must be null or an integer between 0 and 2^53-1")
    }

    if let maxObjectDepthValue, !maxObjectDepthValue.isNull(),
        jsonIntegerValue(maxObjectDepthValue, minimum: 0, maximum: maxSafeInteger) == nil
    {
        return asciiString("serializationOptions.maxObjectDepth must be null or an integer between 0 and 2^53-1")
    }

    if let includeShadowTreeValue {
        var includeShadowTree = WTF.String()
        if !includeShadowTreeValue.asString(&includeShadowTree) {
            return asciiString("serializationOptions.includeShadowTree must be none, open, or all")
        }

        if !equalsASCII(includeShadowTree, "none")
            && !equalsASCII(includeShadowTree, "open")
            && !equalsASCII(includeShadowTree, "all")
        {
            return asciiString("serializationOptions.includeShadowTree must be none, open, or all")
        }
    }

    return WTF.String()
}

// `message` is borrowed read-only for synchronous JSON parsing and rewriting with no re-entrant callbacks.
@_expose(Cxx)
@used
func bidiProcessorRewriteOutgoingMessage(_ message: borrowing WTF.String) -> WTF.String {
    guard let msgValue = WTF.JSONImpl.Value.parseJSONString(message).get() else {
        // The JSON parser limits nesting depth, and the serializer that produced the message doesn't.
        // Answer the command so that the client isn't left waiting.
        guard let commandID = commandIDForUnparsableResponse(message) else {
            return WTF.String()
        }

        let bidiErrorObj = WTF.JSONImpl.Object.create().get()
        bidiErrorObj.setString(WebKit.WebDriverBidiStrings.protocolString(0), WebKit.WebDriverBidiStrings.protocolString(1))
        bidiErrorObj.setString(WebKit.WebDriverBidiStrings.protocolString(1), asciiString("unknown error"))
        bidiErrorObj.setString(WebKit.WebDriverBidiStrings.protocolString(4), asciiString("The command result could not be encoded."))
        bidiErrorObj.setInteger(WebKit.WebDriverBidiStrings.protocolString(2), commandID)
        return bidiErrorObj.toJSONString()
    }

    guard let msgObj = msgValue.asObject().get() else {
        return WTF.String()
    }

    let keyType = WebKit.WebDriverBidiStrings.protocolString(0)
    let keyError = WebKit.WebDriverBidiStrings.protocolString(1)
    let keyID = WebKit.WebDriverBidiStrings.protocolString(2)

    if let internalErrorObj = msgObj.getObject(keyError).get() {
        if let codeField = jsonObjectInteger(internalErrorObj, key: WebKit.WebDriverBidiStrings.protocolString(3)) {
            let keyMessage = WebKit.WebDriverBidiStrings.protocolString(4)
            let bidiErrorObj = WTF.JSONImpl.Object.create().get()
            bidiErrorObj.setString(keyType, keyError)

            let internalMsg = internalErrorObj.getString(keyMessage)
            let msgLength = Int(internalMsg.length())
            if internalMsg.is8Bit() {
                let chars: Span<WTF.Latin1Character> = internalMsg.span8()
                var divot: Int?
                for i in 0..<msgLength where chars[i].value == 0x3B {
                    divot = i
                    break
                }
                if let divot {
                    let errorDetail =
                        divot + 1 >= msgLength
                        ? asciiString("An error occurred.")
                        : WTF.String(chars.extracting((divot + 1)..<msgLength))
                    let mappedCode = bidiErrorCodeFromJSONRPC(codeField) ?? toBidiErrorCode(chars: chars, count: divot)
                    bidiErrorObj.setString(keyMessage, errorDetail)
                    bidiErrorObj.setString(keyError, asciiString(mappedCode))
                } else {
                    let mappedCode = bidiErrorCodeFromJSONRPC(codeField) ?? toBidiErrorCode(chars: chars, count: msgLength)
                    bidiErrorObj.setString(keyMessage, internalMsg)
                    bidiErrorObj.setString(keyError, asciiString(mappedCode))
                }
            } else {
                let units = internalMsg.utf16Units
                if let divot = units.firstIndex(of: 0x3B) {
                    let errorName = Swift.String(decoding: units[..<divot], as: Unicode.UTF16.self)
                    let detailSlice = units[(divot + 1)...]
                    let errorDetail =
                        detailSlice.isEmpty
                        ? asciiString("An error occurred.")
                        : WTF.String(utf16Units: Array(detailSlice))
                    bidiErrorObj.setString(keyMessage, errorDetail)
                    bidiErrorObj.setString(
                        keyError,
                        asciiString(toBidiErrorCode(errorCode: codeField, inspectorInternalMessage: errorName))
                    )
                } else {
                    bidiErrorObj.setString(keyMessage, internalMsg)
                    bidiErrorObj.setString(
                        keyError,
                        asciiString(toBidiErrorCode(errorCode: codeField, inspectorInternalMessage: internalMsg.description))
                    )
                }
            }

            if let commandID = jsonObjectInteger(msgObj, key: keyID) {
                bidiErrorObj.setInteger(keyID, commandID)
            }

            return bidiErrorObj.toJSONString()
        }
        // FIXME: Should we forward some unknown error?
    } else if jsonObjectInteger(msgObj, key: keyID) != nil {
        msgObj.setString(keyType, WebKit.WebDriverBidiStrings.protocolString(5))
    } else {
        msgObj.setString(keyType, WebKit.WebDriverBidiStrings.protocolString(6))
    }

    return msgObj.toJSONString()
}

#endif
