// Copyright (C) 2025-2026 Apple Inc. All rights reserved.
// Copyright (C) 2025 Microsoft Corporation. All rights reserved.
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

private struct RealmKey: Hashable {
    let processID: UInt64
    let objectID: UInt64

    var protocolString: Swift.String {
        "realm-\(processID)-\(objectID)"
    }
}

private struct SwiftRealmInfo {
    var origin: Swift.String
    var type: Inspector.`Protocol`.BidiScript.RealmType
    var context: Swift.String?
    var owners: [RealmKey]
    var associatedTopLevelContexts: Set<Swift.String>
    var creationNotified: Bool
    var frameIdentifier: UInt64?
}

private struct SwiftDedicatedWorkerRealmInfo {
    let workerIdentifier: Swift.String
    let ownerFrameIdentifier: UInt64
    let ownerRealmIdentifier: RealmKey
    let ownerBrowsingContext: Swift.String
}

private enum PreloadScriptContexts {
    case all
    case specific([Swift.String])
}

private struct SwiftPreloadScriptInfo {
    let functionDeclaration: WTF.String
    let arguments: WTF.JSONImpl.Array?
    let contexts: PreloadScriptContexts
    let sandbox: WTF.String
    let userContexts: [Swift.String]?
}

@available(*, unavailable)
extension SwiftPreloadScriptInfo: Sendable {}

private struct ParsedStackFrame {
    let url: Swift.String
    let lineNumber: UInt32
    let columnNumber: UInt32
    let functionName: Swift.String
}

private struct ParsedStackTrace {
    var callFrames: [ParsedStackFrame] = []
    var topLineNumber: UInt32 = 0
    var topColumnNumber: UInt32 = 0
}

private func jsonArrayBase(_ array: WTF.JSONImpl.Array) -> WTF.JSONImpl.ArrayBase {
    array
}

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

private func validateSerializationOptions(_ options: WTF.JSONImpl.Object) -> Swift.String? {
    if let maxDomDepthValue = options.getValue(WTF.String(fromUTF8: "maxDomDepth")).get(),
        !maxDomDepthValue.isNull(),
        jsonIntegerValue(maxDomDepthValue, minimum: 0, maximum: maxSafeInteger) == nil
    {
        return "serializationOptions.maxDomDepth must be null or an integer between 0 and 2^53-1"
    }

    if let maxObjectDepthValue = options.getValue(WTF.String(fromUTF8: "maxObjectDepth")).get(),
        !maxObjectDepthValue.isNull(),
        jsonIntegerValue(maxObjectDepthValue, minimum: 0, maximum: maxSafeInteger) == nil
    {
        return "serializationOptions.maxObjectDepth must be null or an integer between 0 and 2^53-1"
    }

    if let includeShadowTreeValue = options.getValue(WTF.String(fromUTF8: "includeShadowTree")).get() {
        var includeShadowTree = WTF.String()
        if !includeShadowTreeValue.asString(&includeShadowTree) {
            return "serializationOptions.includeShadowTree must be none, open, or all"
        }
        let value = includeShadowTree.description
        if value != "none" && value != "open" && value != "all" {
            return "serializationOptions.includeShadowTree must be none, open, or all"
        }
    }

    return nil
}

private func updateValidatedDepthParameter(
    _ options: WTF.JSONImpl.Object,
    key: Swift.String,
    depth: inout Double?
) -> Bool {
    guard let json = options.getValue(WTF.String(fromUTF8: key)).get() else {
        return true
    }
    if json.isNull() {
        depth = nil
        return true
    }
    guard let value = jsonIntegerValue(json, minimum: 0, maximum: maxSafeInteger) else {
        return false
    }
    depth = value
    return true
}

private func isValidObjectIdentifier(_ value: UInt64) -> Bool {
    value != 0 && value != UInt64.max && value != UInt64.max - 1
}

private func parseUnsignedDecimal(_ string: Substring) -> UInt64? {
    guard !string.isEmpty else {
        return nil
    }
    var value: UInt64 = 0
    for byte in string.utf8 {
        guard byte >= 0x30 && byte <= 0x39 else {
            return nil
        }
        let digit = UInt64(byte - 0x30)
        let (product, mulOverflow) = value.multipliedReportingOverflow(by: 10)
        if mulOverflow {
            return nil
        }
        let (nextValue, addOverflow) = product.addingReportingOverflow(digit)
        if addOverflow {
            return nil
        }
        value = nextValue
    }
    return value
}

private func parseRealmIdentifier(_ realmID: Swift.String) -> RealmKey? {
    guard realmID.hasPrefix("realm-") else {
        return nil
    }
    let serialized = realmID.dropFirst(6)
    guard let separator = serialized.firstIndex(of: "-") else {
        return nil
    }
    let processPart = serialized[..<separator]
    let afterSeparator = serialized.index(after: separator)
    let objectPart = serialized[afterSeparator...]
    guard !processPart.isEmpty, !objectPart.isEmpty, !objectPart.contains("-") else {
        return nil
    }
    guard let processID = parseUnsignedDecimal(processPart),
        isValidObjectIdentifier(processID),
        let objectID = parseUnsignedDecimal(objectPart),
        isValidObjectIdentifier(objectID)
    else {
        return nil
    }
    return RealmKey(processID: processID, objectID: objectID)
}

private func isValidRemoteValueType(_ typeString: Swift.String) -> Bool {
    switch typeString {
    case "array", "arraybuffer", "bigint", "boolean", "date", "error", "function",
        "generator", "htmlcollection", "map", "node", "nodelist", "null", "number",
        "object", "promise", "proxy", "regexp", "set", "string", "symbol",
        "typedarray", "undefined", "weakmap", "weakset", "window":
        return true
    default:
        return false
    }
}

private func isSpaceOrNewline(_ scalar: Unicode.Scalar) -> Bool {
    let value = scalar.value
    if value <= 0x7F {
        return value == 0x20 || (value >= 0x09 && value <= 0x0D)
    }
    return scalar.properties.isWhitespace
}

private func trimSpaceOrNewline(_ string: Substring) -> Substring {
    var start = string.startIndex
    var end = string.endIndex
    while start < end, let scalar = string[start...].unicodeScalars.first, isSpaceOrNewline(scalar) {
        start = string.unicodeScalars.index(after: start)
    }
    while end > start {
        let prev = string.unicodeScalars.index(before: end)
        guard isSpaceOrNewline(string.unicodeScalars[prev]) else {
            break
        }
        end = prev
    }
    return string[start..<end]
}

private func parseStackTrace(_ stackTraceString: Swift.String) -> ParsedStackTrace {
    var result = ParsedStackTrace()
    var hasTopFrame = false

    for rawLine in stackTraceString.split(separator: "\n", omittingEmptySubsequences: false) {
        let trimmed = trimSpaceOrNewline(rawLine)
        if trimmed.isEmpty {
            continue
        }

        // JSC stack-frame format: "functionName@url:line:column"
        guard let atSign = trimmed.firstIndex(of: "@") else {
            continue
        }

        let functionName = trimSpaceOrNewline(trimmed[..<atSign])
        let location = trimmed[trimmed.index(after: atSign)...]

        guard let lastColon = location.lastIndex(of: ":"), lastColon > location.startIndex else {
            continue
        }
        let beforeLastColon = location[..<lastColon]
        guard let secondLastColon = beforeLastColon.lastIndex(of: ":") else {
            continue
        }

        let linePart = beforeLastColon[beforeLastColon.index(after: secondLastColon)...]
        let colPart = location[location.index(after: lastColon)...]
        guard let parsedLine = parseUnsignedDecimal(linePart),
            let parsedCol = parseUnsignedDecimal(colPart),
            parsedLine > 0, parsedLine <= UInt64(UInt32.max),
            parsedCol > 0, parsedCol <= UInt64(UInt32.max)
        else {
            continue
        }

        let lineNumber = UInt32(parsedLine - 1)
        let columnNumber = UInt32(parsedCol - 1)
        let url = Swift.String(beforeLastColon[..<secondLastColon])
        result.callFrames.append(
            ParsedStackFrame(
                url: url,
                lineNumber: lineNumber,
                columnNumber: columnNumber,
                functionName: Swift.String(functionName)
            )
        )

        if !hasTopFrame {
            result.topLineNumber = lineNumber
            result.topColumnNumber = columnNumber
            hasTopFrame = true
        }
    }

    return result
}

// The WebProcess identifies a window by the identifier of its frame, which only the UI process can
// map to a browsing context id. This visits every place where a remote value can hold another, so a
// WebProcess can't put a window where a client would read it without the window being checked.
private func resolveWindowContexts(_ value: WTF.JSONImpl.Value, session: WebKit.WebAutomationSession) {
    if let array = value.asArray().get() {
        let arrayBase = jsonArrayBase(array)
        for index in 0..<arrayBase.length() {
            resolveWindowContexts(arrayBase.get(index).get(), session: session)
        }
        return
    }

    guard let remoteValue = value.asObject().get() else {
        return
    }

    let type = remoteValue.getString(WTF.String(fromUTF8: "type")).description
    guard let contents = remoteValue.getValue(WTF.String(fromUTF8: "value")).get() else {
        return
    }

    // A node's value holds remote values only as its children and shadow root. Its attributes aren't
    // remote values, even when they are named type and value.
    if type == "node" {
        if let properties = contents.asObject().get() {
            if let children = properties.getValue(WTF.String(fromUTF8: "children")).get() {
                resolveWindowContexts(children, session: session)
            }
            if let shadowRoot = properties.getValue(WTF.String(fromUTF8: "shadowRoot")).get() {
                resolveWindowContexts(shadowRoot, session: session)
            }
        }
        return
    }

    if type != "window" {
        resolveWindowContexts(contents, session: session)
        return
    }

    let properties = contents.asObject().get()
    let rawFrameIDString = properties?.getString(WTF.String(fromUTF8: "context")).description ?? ""
    guard let properties, let rawFrameID = parseUnsignedDecimal(rawFrameIDString[...]) else {
        remoteValue.remove(WTF.String(fromUTF8: "value"))
        return
    }

    let handle = WebKit.BidiScriptAgentSupport.resolveWindowContextHandle(session, rawFrameID)
    if handle.isNull() {
        remoteValue.remove(WTF.String(fromUTF8: "value"))
        return
    }

    properties.setString(WTF.String(fromUTF8: "context"), handle)
}

private func populateNormalizedRemoteValue(from jsonValue: WTF.JSONImpl.Value?, into outObject: WTF.JSONImpl.Object) {
    guard let object = jsonValue?.asObject().get() else {
        outObject.setString(WTF.String(fromUTF8: "type"), WTF.String(fromUTF8: "undefined"))
        return
    }

    let typeString = object.getString(WTF.String(fromUTF8: "type"))
    if !isValidRemoteValueType(typeString.description) {
        outObject.setString(WTF.String(fromUTF8: "type"), WTF.String(fromUTF8: "undefined"))
        return
    }

    outObject.setString(WTF.String(fromUTF8: "type"), typeString)
    if let value = object.getValue(WTF.String(fromUTF8: "value")).get() {
        WebKit.BidiScriptAgentSupport.setJSONValue(outObject, WTF.String(fromUTF8: "value"), value)
    }
    let sharedID = object.getString(WTF.String(fromUTF8: "sharedId"))
    if !sharedID.isNull() {
        outObject.setString(WTF.String(fromUTF8: "sharedId"), sharedID)
    }
    let handle = object.getString(WTF.String(fromUTF8: "handle"))
    if !handle.isNull() {
        outObject.setString(WTF.String(fromUTF8: "handle"), handle)
    }
    let internalID = object.getString(WTF.String(fromUTF8: "internalId"))
    if !internalID.isNull() {
        outObject.setString(WTF.String(fromUTF8: "internalId"), internalID)
    }
}

// parseLocalValue validates the complete LocalValue tree and produces a deserialized value when
// buildDeserialized is true. The validation-only path avoids constructing a discarded JSON tree.
private func parseLocalValue(
    _ jsonValue: WTF.JSONImpl.Value,
    buildDeserialized: Bool,
    usesUnsupportedType: inout Bool,
    usesHandle: inout Bool
) -> (valid: Bool, value: WTF.JSONImpl.Value?) {
    // FIXME: Implement RemoteReference and Channel types instead of using null placeholders.
    guard let object = jsonValue.asObject().get() else {
        return (false, nil)
    }

    // RemoteReference alternatives take precedence over the other union members.
    let sharedIDField = object.getValue(WTF.String(fromUTF8: "sharedId")).get()
    let handleField = object.getValue(WTF.String(fromUTF8: "handle")).get()
    if sharedIDField != nil || handleField != nil {
        var sharedID = WTF.String()
        if let sharedIDField, !sharedIDField.asString(&sharedID) {
            return (false, nil)
        }
        var handle = WTF.String()
        if let handleField, !handleField.asString(&handle) {
            return (false, nil)
        }
        if sharedID.isNull() && handle.isNull() {
            return (false, nil)
        }
        if sharedID.isNull() {
            usesHandle = true
        }
        return (true, buildDeserialized ? WTF.JSONImpl.Value.null().get() : nil)
    }

    var typeWTFString = WTF.String()
    if !object.getString(WTF.String(fromUTF8: "type"), &typeWTFString) {
        return (false, nil)
    }
    let typeString = typeWTFString.description

    switch typeString {
    case "channel":
        guard let value = object.getObject(WTF.String(fromUTF8: "value")).get() else {
            return (false, nil)
        }
        var channel = WTF.String()
        if !value.getString(WTF.String(fromUTF8: "channel"), &channel) {
            return (false, nil)
        }
        if let ownershipField = value.getValue(WTF.String(fromUTF8: "ownership")).get() {
            var ownership = WTF.String()
            if !ownershipField.asString(&ownership) {
                return (false, nil)
            }
            let ownershipString = ownership.description
            if ownershipString != "root" && ownershipString != "none" {
                return (false, nil)
            }
        }
        if let optionsField = value.getValue(WTF.String(fromUTF8: "serializationOptions")).get() {
            guard let optionsObject = optionsField.asObject().get(),
                validateSerializationOptions(optionsObject) == nil
            else {
                return (false, nil)
            }
        }
        usesUnsupportedType = true
        return (true, buildDeserialized ? WTF.JSONImpl.Value.null().get() : nil)

    case "string", "bigint", "date":
        guard let value = object.getValue(WTF.String(fromUTF8: "value")).get() else {
            return (false, nil)
        }
        var stringValue = WTF.String()
        if !value.asString(&stringValue) {
            return (false, nil)
        }
        return (true, buildDeserialized ? WTF.JSONImpl.Value.create(stringValue).get() : nil)

    case "number":
        guard let value = object.getValue(WTF.String(fromUTF8: "value")).get() else {
            return (false, nil)
        }
        if let number = Optional(fromCxx: value.asDouble()) {
            return (true, buildDeserialized ? WTF.JSONImpl.Value.create(number).get() : nil)
        }
        var specialValue = WTF.String()
        if !value.asString(&specialValue) {
            return (false, nil)
        }
        let special = specialValue.description
        if special != "NaN" && special != "Infinity" && special != "-Infinity" && special != "-0" {
            return (false, nil)
        }
        return (true, buildDeserialized ? WTF.JSONImpl.Value.create(specialValue).get() : nil)

    case "boolean":
        guard let value = object.getValue(WTF.String(fromUTF8: "value")).get(),
            let booleanValue = Optional(fromCxx: value.asBoolean())
        else {
            return (false, nil)
        }
        return (true, buildDeserialized ? WTF.JSONImpl.Value.create(booleanValue).get() : nil)

    case "undefined", "null":
        return (true, buildDeserialized ? WTF.JSONImpl.Value.null().get() : nil)

    case "regexp":
        guard let value = object.getObject(WTF.String(fromUTF8: "value")).get() else {
            return (false, nil)
        }
        var pattern = WTF.String()
        if !value.getString(WTF.String(fromUTF8: "pattern"), &pattern) {
            return (false, nil)
        }
        if let flagsField = value.getValue(WTF.String(fromUTF8: "flags")).get() {
            var flags = WTF.String()
            if !flagsField.asString(&flags) {
                return (false, nil)
            }
        }
        return (true, buildDeserialized ? value : nil)

    case "array", "set":
        guard let valueArray = object.getArray(WTF.String(fromUTF8: "value")).get() else {
            return (false, nil)
        }
        let valueArrayBase = jsonArrayBase(valueArray)
        let resultArray = buildDeserialized ? WTF.JSONImpl.Array.create().get() : nil
        for index in 0..<valueArrayBase.length() {
            let parsed = parseLocalValue(
                valueArrayBase.get(index).get(),
                buildDeserialized: buildDeserialized,
                usesUnsupportedType: &usesUnsupportedType,
                usesHandle: &usesHandle
            )
            if !parsed.valid {
                return (false, nil)
            }
            if let resultArray, let element = parsed.value {
                WebKit.BidiScriptAgentSupport.pushJSONValue(resultArray, element)
            }
        }
        return (true, resultArray)

    case "object":
        guard let valueArray = object.getArray(WTF.String(fromUTF8: "value")).get() else {
            return (false, nil)
        }
        let valueArrayBase = jsonArrayBase(valueArray)
        let resultObject = buildDeserialized ? WTF.JSONImpl.Object.create().get() : nil
        for index in 0..<valueArrayBase.length() {
            guard let pairArray = valueArrayBase.get(index).get().asArray().get() else {
                return (false, nil)
            }
            let pairBase = jsonArrayBase(pairArray)
            if pairBase.length() != 2 {
                return (false, nil)
            }

            let parsedValue = parseLocalValue(
                pairBase.get(1).get(),
                buildDeserialized: buildDeserialized,
                usesUnsupportedType: &usesUnsupportedType,
                usesHandle: &usesHandle
            )
            if !parsedValue.valid {
                return (false, nil)
            }

            var key = WTF.String()
            let keyElement = pairBase.get(0).get()
            if !keyElement.asString(&key) {
                let parsedKey = parseLocalValue(
                    keyElement,
                    buildDeserialized: buildDeserialized,
                    usesUnsupportedType: &usesUnsupportedType,
                    usesHandle: &usesHandle
                )
                if !parsedKey.valid {
                    return (false, nil)
                }
                if buildDeserialized {
                    guard let deserializedKey = parsedKey.value, deserializedKey.asString(&key) else {
                        continue
                    }
                }
            }

            if let resultObject, let entryValue = parsedValue.value {
                WebKit.BidiScriptAgentSupport.setJSONValue(resultObject, key, entryValue)
            }
        }
        return (true, resultObject)

    case "map":
        guard let valueArray = object.getArray(WTF.String(fromUTF8: "value")).get() else {
            return (false, nil)
        }
        let valueArrayBase = jsonArrayBase(valueArray)
        let resultArray = buildDeserialized ? WTF.JSONImpl.Array.create().get() : nil
        for index in 0..<valueArrayBase.length() {
            guard let pairArray = valueArrayBase.get(index).get().asArray().get() else {
                return (false, nil)
            }
            let pairBase = jsonArrayBase(pairArray)
            if pairBase.length() != 2 {
                return (false, nil)
            }

            let entryArray = buildDeserialized ? WTF.JSONImpl.Array.create().get() : nil
            var key = WTF.String()
            let keyElement = pairBase.get(0).get()
            if keyElement.asString(&key) {
                if let entryArray {
                    entryArray.pushString(key)
                }
            } else {
                let parsedKey = parseLocalValue(
                    keyElement,
                    buildDeserialized: buildDeserialized,
                    usesUnsupportedType: &usesUnsupportedType,
                    usesHandle: &usesHandle
                )
                if !parsedKey.valid {
                    return (false, nil)
                }
                if let entryArray, let deserializedKey = parsedKey.value {
                    WebKit.BidiScriptAgentSupport.pushJSONValue(entryArray, deserializedKey)
                }
            }

            let parsedValue = parseLocalValue(
                pairBase.get(1).get(),
                buildDeserialized: buildDeserialized,
                usesUnsupportedType: &usesUnsupportedType,
                usesHandle: &usesHandle
            )
            if !parsedValue.valid {
                return (false, nil)
            }
            if let resultArray, let entryArray, let entryValue = parsedValue.value {
                WebKit.BidiScriptAgentSupport.pushJSONValue(entryArray, entryValue)
                WebKit.BidiScriptAgentSupport.pushJSONValue(resultArray, entryArray)
            }
        }
        return (true, resultArray)

    default:
        return (false, nil)
    }
}

private func makeStringVector(_ strings: [Swift.String]) -> WebKit.BidiScriptAgentSupport.StringVector {
    var vector = WebKit.BidiScriptAgentSupport.StringVector()
    for string in strings {
        vector.append(consuming: WTF.String(fromUTF8: string))
    }
    return vector
}

@_expose(Cxx)
final class BidiScriptAgentSwiftState {
    private var browsingContextToRealmID: [Swift.String: RealmKey] = [:]
    private var activeRealms: [RealmKey: SwiftRealmInfo] = [:]
    private var dedicatedWorkerRealms: [RealmKey: SwiftDedicatedWorkerRealmInfo] = [:]
    private var preloadScripts: [(id: UInt64, info: SwiftPreloadScriptInfo)] = []

    @used
    init() {}

    @used
    func formatRealmIdentifier(_ processID: UInt64, _ objectID: UInt64) -> WTF.String {
        WTF.String(fromUTF8: RealmKey(processID: processID, objectID: objectID).protocolString)
    }

    @used
    func generateRealmIDForBrowsingContext(_ browsingContext: consuming WTF.String) -> WTF.String {
        let contextString = browsingContext.description
        if let realmKey = browsingContextToRealmID[contextString] {
            return WTF.String(fromUTF8: realmKey.protocolString)
        }
        return WTF.String(fromUTF8: "realm-\(contextString)")
    }

    @used
    func prepareCallFunction(
        _ target: WTF.JSONImpl.Object,
        _ arguments: WTF.JSONImpl.Array?,
        _ optionalSerializationOptions: WTF.JSONImpl.Object?,
        _ optionalThis: WTF.JSONImpl.Object?,
        _ session: WebKit.WebAutomationSession?,
        _ outArgumentsArray: WTF.JSONImpl.Array,
        _ outPrepared: inout WebKit.BidiScriptAgentSupport.PreparedScriptTarget
    ) {
        guard let session else {
            outPrepared.error = WTF.String(fromUTF8: "InternalError")
            return
        }

        // Validate the complete request before resolving its target so malformed parameters take
        // precedence over missing contexts or realms.
        var contextTarget = WTF.String()
        var realmTarget = WTF.String()
        var sandbox = WTF.String()

        if let contextJSON = target.getValue(WTF.String(fromUTF8: "context")).get() {
            if !contextJSON.asString(&contextTarget) {
                outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                return
            }
            if let sandboxValue = target.getValue(WTF.String(fromUTF8: "sandbox")).get() {
                if !sandboxValue.asString(&sandbox) {
                    outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                    return
                }
            }
        } else if let realmJSON = target.getValue(WTF.String(fromUTF8: "realm")).get() {
            if !realmJSON.asString(&realmTarget) {
                outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                return
            }
        } else {
            outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
            return
        }

        var usesUnsupportedType = false
        var usesHandle = false
        if let arguments {
            let argumentsBase = jsonArrayBase(arguments)
            for index in 0..<argumentsBase.length() {
                let argument = argumentsBase.get(index).get()
                let parsed = parseLocalValue(
                    argument,
                    buildDeserialized: false,
                    usesUnsupportedType: &usesUnsupportedType,
                    usesHandle: &usesHandle
                )
                if !parsed.valid {
                    outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                    return
                }
                WebKit.BidiScriptAgentSupport.pushJSONValue(outArgumentsArray, argument)
            }
        }

        if let optionalThis {
            let parsed = parseLocalValue(
                optionalThis,
                buildDeserialized: false,
                usesUnsupportedType: &usesUnsupportedType,
                usesHandle: &usesHandle
            )
            if !parsed.valid {
                outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                return
            }
        }

        if let optionalSerializationOptions, let validationError = validateSerializationOptions(optionalSerializationOptions) {
            outPrepared.error = WTF.String(fromUTF8: "InvalidParameter;\(validationError)")
            return
        }

        let browsingContext: WTF.String
        if !contextTarget.isNull() {
            if contextTarget.isEmpty() {
                outPrepared.error = WTF.String(fromUTF8: "FrameNotFound")
                return
            }
            browsingContext = contextTarget
        } else {
            if realmTarget.isEmpty() {
                outPrepared.error = WTF.String(fromUTF8: "FrameNotFound")
                return
            }
            guard let realmKey = parseRealmIdentifier(realmTarget.description),
                let realmBrowsingContext = activeRealms[realmKey]?.context
            else {
                outPrepared.error = WTF.String(fromUTF8: "FrameNotFound")
                return
            }
            outPrepared.hasTargetRealm = true
            outPrepared.targetRealmProcessID = realmKey.processID
            outPrepared.targetRealmObjectID = realmKey.objectID
            browsingContext = WTF.String(fromUTF8: realmBrowsingContext)
        }

        var topLevelHandle = WTF.String()
        var frameHandle = WTF.String()
        var extractError = WTF.String()
        if !WebKit.BidiScriptAgentSupport.extractBrowsingContextHandles(
            session,
            browsingContext,
            &topLevelHandle,
            &frameHandle,
            &extractError
        ) {
            outPrepared.error = extractError
            return
        }

        // SerializationOptions defaults: DOM depth 0, object depth unlimited, and no shadow-tree children.
        var maxObjectDepth: Double?
        var maxDomDepth: Double? = 0.0
        var includeShadowTree = WTF.String(fromUTF8: "none")
        if let optionalSerializationOptions {
            if !updateValidatedDepthParameter(optionalSerializationOptions, key: "maxObjectDepth", depth: &maxObjectDepth)
                || !updateValidatedDepthParameter(optionalSerializationOptions, key: "maxDomDepth", depth: &maxDomDepth)
            {
                outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                return
            }
            let value = optionalSerializationOptions.getString(WTF.String(fromUTF8: "includeShadowTree"))
            if !value.isNull() {
                includeShadowTree = value
            }
        }

        if !sandbox.isEmpty() {
            outPrepared.error = WTF.String(fromUTF8: "NotImplemented;Sandbox targets are not supported yet.")
            return
        }
        // FIXME: Fail on a handle when it's deserialized, so that errors from earlier values come first. <https://webkit.org/b/328254>
        if usesHandle {
            outPrepared.error = WTF.String(fromUTF8: "NoSuchHandle")
            return
        }
        if usesUnsupportedType {
            outPrepared.error = WTF.String(fromUTF8: "NotImplemented;Channels are not supported yet.")
            return
        }

        outPrepared.topLevelContextHandle = topLevelHandle
        outPrepared.frameHandle = frameHandle
        if let maxObjectDepth {
            outPrepared.maxObjectDepth = .init(maxObjectDepth)
        }
        if let maxDomDepth {
            outPrepared.maxDomDepth = .init(maxDomDepth)
        }
        outPrepared.includeShadowTree = includeShadowTree
    }

    @used
    func disown(
        _ handles: WTF.JSONImpl.Array,
        _ target: WTF.JSONImpl.Object,
        _ session: WebKit.WebAutomationSession?
    ) -> WTF.String {
        guard let session else {
            return WTF.String(fromUTF8: "InternalError")
        }

        var browsingContext = WTF.String()
        var realmID = WTF.String()
        var sandbox = WTF.String()
        let hasBrowsingContext = target.getValue(WTF.String(fromUTF8: "context")).get() != nil
        let hasRealm = target.getValue(WTF.String(fromUTF8: "realm")).get() != nil
        let hasSandbox = target.getValue(WTF.String(fromUTF8: "sandbox")).get() != nil

        if (hasBrowsingContext && !target.getString(WTF.String(fromUTF8: "context"), &browsingContext))
            || (hasRealm && !target.getString(WTF.String(fromUTF8: "realm"), &realmID))
            || (hasSandbox && !target.getString(WTF.String(fromUTF8: "sandbox"), &sandbox))
            || (!hasRealm && !hasBrowsingContext)
        {
            return WTF.String(fromUTF8: "InvalidParameter")
        }

        // Validate realm identifier early, even when context is also provided.
        var parsedRealmKey: RealmKey?
        if hasRealm {
            guard let realmKey = parseRealmIdentifier(realmID.description) else {
                return WTF.String(fromUTF8: "FrameNotFound")
            }
            parsedRealmKey = realmKey
        }

        if !hasBrowsingContext {
            guard let realmKey = parsedRealmKey, let resolved = activeRealms[realmKey]?.context else {
                return WTF.String(fromUTF8: "FrameNotFound")
            }
            browsingContext = WTF.String(fromUTF8: resolved)
        }

        var topLevelHandle = WTF.String()
        var frameHandle = WTF.String()
        var extractError = WTF.String()
        if !WebKit.BidiScriptAgentSupport.extractBrowsingContextHandles(
            session,
            browsingContext,
            &topLevelHandle,
            &frameHandle,
            &extractError
        ) {
            return extractError
        }

        let handlesBase = jsonArrayBase(handles)
        for index in 0..<handlesBase.length() {
            var handleString = WTF.String()
            if !handlesBase.get(index).get().asString(&handleString) {
                return WTF.String(fromUTF8: "InvalidParameter")
            }
        }

        // No handles exist yet, because resultOwnership="root" isn't implemented, and the spec
        // ignores unknown handles. So there is nothing to release.
        // FIXME: Release the handles in the WebProcess once they exist. <https://webkit.org/b/328254>
        return WTF.String()
    }

    @used
    func prepareEvaluate(
        _ target: WTF.JSONImpl.Object,
        _ optionalSerializationOptions: WTF.JSONImpl.Object?,
        _ session: WebKit.WebAutomationSession?,
        _ outPrepared: inout WebKit.BidiScriptAgentSupport.PreparedScriptTarget
    ) {
        guard let session else {
            outPrepared.error = WTF.String(fromUTF8: "InternalError")
            return
        }

        // FIXME: Add full parameter validation (resultOwnership, sandbox, realm targets, etc.)
        // https://bugs.webkit.org/show_bug.cgi?id=288060
        let browsingContext = target.getString(WTF.String(fromUTF8: "context"))

        var topLevelHandle = WTF.String()
        var frameHandle = WTF.String()
        var extractError = WTF.String()
        if !WebKit.BidiScriptAgentSupport.extractBrowsingContextHandles(
            session,
            browsingContext,
            &topLevelHandle,
            &frameHandle,
            &extractError
        ) {
            outPrepared.error = extractError
            return
        }

        var maxObjectDepth: Double?
        var maxDomDepth: Double? = 0.0
        var includeShadowTree = WTF.String(fromUTF8: "none")
        if let optionalSerializationOptions {
            if !updateValidatedDepthParameter(optionalSerializationOptions, key: "maxDomDepth", depth: &maxDomDepth)
                || !updateValidatedDepthParameter(optionalSerializationOptions, key: "maxObjectDepth", depth: &maxObjectDepth)
            {
                outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                return
            }

            if let includeShadowTreeJSON = optionalSerializationOptions.getValue(WTF.String(fromUTF8: "includeShadowTree")).get() {
                var value = WTF.String()
                if !includeShadowTreeJSON.asString(&value) {
                    outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                    return
                }
                let shadowString = value.description
                if shadowString != "none" && shadowString != "open" && shadowString != "all" {
                    outPrepared.error = WTF.String(fromUTF8: "InvalidParameter")
                    return
                }
                includeShadowTree = value
            }
        }

        outPrepared.topLevelContextHandle = topLevelHandle
        outPrepared.frameHandle = frameHandle
        outPrepared.browsingContext = browsingContext
        if let maxObjectDepth {
            outPrepared.maxObjectDepth = .init(maxObjectDepth)
        }
        if let maxDomDepth {
            outPrepared.maxDomDepth = .init(maxDomDepth)
        }
        outPrepared.includeShadowTree = includeShadowTree
    }

    @used
    func parseEvaluateResult(
        _ serializedResult: consuming WTF.String,
        _ session: WebKit.WebAutomationSession?,
        _ outRemoteValueObject: WTF.JSONImpl.Object,
        _ outStackFrames: WTF.JSONImpl.Array,
        _ outParsed: inout WebKit.BidiScriptAgentSupport.ParsedEvaluateResult
    ) {
        guard let session else {
            outParsed.error = WTF.String(fromUTF8: "InternalError")
            return
        }

        guard let parsedResult = WTF.JSONImpl.Value.parseJSONString(serializedResult).get(),
            let resultObject = parsedResult.asObject().get(),
            let success = Optional(fromCxx: resultObject.getBoolean(WTF.String(fromUTF8: "success")))
        else {
            outParsed.error = WTF.String(fromUTF8: "InternalError;Malformed script result")
            return
        }

        if !success {
            guard let exceptionObject = resultObject.getObject(WTF.String(fromUTF8: "error")).get() else {
                outParsed.error = WTF.String(fromUTF8: "InternalError;Malformed script result")
                return
            }

            if let exceptionValue = exceptionObject.getValue(WTF.String(fromUTF8: "exception")).get() {
                resolveWindowContexts(exceptionValue, session: session)
            }

            let message = exceptionObject.getString(WTF.String(fromUTF8: "message"))
            let exceptionMessage = message.isNull() ? WTF.String(fromUTF8: "JavaScript exception occurred") : message

            let stack = exceptionObject.getString(WTF.String(fromUTF8: "stack"))
            let parsedStack = stack.isNull() ? ParsedStackTrace() : parseStackTrace(stack.description)

            if let serializedException = exceptionObject.getValue(WTF.String(fromUTF8: "exception")).get() {
                populateNormalizedRemoteValue(from: serializedException, into: outRemoteValueObject)
            } else {
                let errorObject = WTF.JSONImpl.Object.create().get()
                let name = exceptionObject.getString(WTF.String(fromUTF8: "name"))
                errorObject.setString(WTF.String(fromUTF8: "name"), name.isNull() ? WTF.String(fromUTF8: "Error") : name)
                errorObject.setString(WTF.String(fromUTF8: "message"), exceptionMessage)
                if !stack.isNull() {
                    errorObject.setString(WTF.String(fromUTF8: "stack"), stack)
                }
                outRemoteValueObject.setString(WTF.String(fromUTF8: "type"), WTF.String(fromUTF8: "error"))
                WebKit.BidiScriptAgentSupport.setJSONValue(outRemoteValueObject, WTF.String(fromUTF8: "value"), errorObject)
            }

            for frame in parsedStack.callFrames {
                let frameObject = WTF.JSONImpl.Object.create().get()
                frameObject.setInteger(WTF.String(fromUTF8: "lineNumber"), Int32(bitPattern: frame.lineNumber))
                frameObject.setInteger(WTF.String(fromUTF8: "columnNumber"), Int32(bitPattern: frame.columnNumber))
                frameObject.setString(WTF.String(fromUTF8: "functionName"), WTF.String(fromUTF8: frame.functionName))
                frameObject.setString(WTF.String(fromUTF8: "url"), WTF.String(fromUTF8: frame.url))
                WebKit.BidiScriptAgentSupport.pushJSONValue(outStackFrames, frameObject)
            }

            outParsed.isException = true
            outParsed.exceptionText = exceptionMessage
            outParsed.lineNumber = parsedStack.topLineNumber
            outParsed.columnNumber = parsedStack.topColumnNumber
            return
        }

        guard let resultValue = resultObject.getValue(WTF.String(fromUTF8: "result")).get(),
            resultValue.asObject().get() != nil
        else {
            outParsed.error = WTF.String(fromUTF8: "InternalError;Malformed script result")
            return
        }

        resolveWindowContexts(resultValue, session: session)
        populateNormalizedRemoteValue(from: resultValue, into: outRemoteValueObject)
        outParsed.isException = false
    }

    @used
    func validateGetRealms(
        _ optionalBrowsingContext: consuming WTF.String,
        _ hasRealmType: Bool,
        _ realmType: Inspector.`Protocol`.BidiScript.RealmType,
        _ session: WebKit.WebAutomationSession?,
        _ outTargetPageHandle: inout WTF.String,
        _ outShortCircuitEmpty: inout Bool
    ) -> WTF.String {
        guard let session else {
            return WTF.String(fromUTF8: "InternalError")
        }

        if !optionalBrowsingContext.isEmpty() {
            var topLevelHandle = WTF.String()
            var frameHandle = WTF.String()
            var extractError = WTF.String()
            if !WebKit.BidiScriptAgentSupport.extractBrowsingContextHandles(
                session,
                optionalBrowsingContext,
                &topLevelHandle,
                &frameHandle,
                &extractError
            ) {
                return extractError
            }
            if !WebKit.BidiScriptAgentSupport.hasPageForHandle(session, topLevelHandle) {
                return WTF.String(fromUTF8: "FrameNotFound")
            }
            outTargetPageHandle = topLevelHandle
        }

        if hasRealmType && realmType != .Window {
            outShortCircuitEmpty = true
            return WTF.String()
        }

        outShortCircuitEmpty = false
        return WTF.String()
    }

    @used
    func windowRealmInfoFields(
        _ processID: UInt64,
        _ objectID: UInt64,
        _ frameID: UInt64,
        _ outFields: inout WebKit.BidiScriptAgentSupport.RealmInfoFields
    ) -> Bool {
        let key = RealmKey(processID: processID, objectID: objectID)
        guard let activeRealm = activeRealms[key],
            activeRealm.type == .Window,
            let context = activeRealm.context,
            activeRealm.frameIdentifier == frameID
        else {
            return false
        }

        outFields.realm = WTF.String(fromUTF8: key.protocolString)
        outFields.origin = WTF.String(fromUTF8: activeRealm.origin)
        outFields.type = activeRealm.type
        outFields.context = WTF.String(fromUTF8: context)
        outFields.owners = makeStringVector(activeRealm.owners.map(\.protocolString))
        return true
    }

    @used
    func addPreloadScript(
        _ functionDeclaration: consuming WTF.String,
        _ optionalArguments: WTF.JSONImpl.Array?,
        _ optionalContexts: WTF.JSONImpl.Array?,
        _ optionalSandbox: consuming WTF.String,
        _ optionalUserContexts: WTF.JSONImpl.Array?,
        _ session: WebKit.WebAutomationSession?,
        _ scriptID: UInt64,
        _ outScriptHandle: inout WTF.String
    ) -> WTF.String {
        // FIXME: Add resource limits to prevent denial of service <https://webkit.org/b/288057>
        if functionDeclaration.isEmpty() {
            return WTF.String(fromUTF8: "InvalidParameter;functionDeclaration cannot be empty")
        }

        if optionalContexts != nil && optionalUserContexts != nil {
            return WTF.String(fromUTF8: "InvalidParameter;contexts and userContexts are mutually exclusive")
        }

        var contexts = PreloadScriptContexts.all
        if let optionalContexts {
            let contextsBase = jsonArrayBase(optionalContexts)
            if contextsBase.length() == 0 {
                return WTF.String(fromUTF8: "InvalidParameter;contexts array cannot be empty")
            }

            var contextList: [Swift.String] = []
            for index in 0..<contextsBase.length() {
                var context = WTF.String()
                if !contextsBase.get(index).get().asString(&context) {
                    return WTF.String(fromUTF8: "InvalidParameter;contexts array must contain only strings")
                }

                guard let session else {
                    return WTF.String(fromUTF8: "InternalError")
                }
                if !WebKit.BidiScriptAgentSupport.hasPageForHandle(session, context) {
                    return WTF.String(fromUTF8: "FrameNotFound")
                }

                let contextString = context.description
                if !contextString.hasPrefix("page-") {
                    return WTF.String(fromUTF8: "InvalidParameter;contexts must be top-level browsing contexts")
                }
                contextList.append(contextString)
            }
            contexts = .specific(contextList)
        }

        var userContexts: [Swift.String]?
        if let optionalUserContexts {
            let userContextsBase = jsonArrayBase(optionalUserContexts)
            if userContextsBase.length() == 0 {
                return WTF.String(fromUTF8: "InvalidParameter;userContexts array cannot be empty")
            }

            var userContextList: [Swift.String] = []
            for index in 0..<userContextsBase.length() {
                var userContext = WTF.String()
                if !userContextsBase.get(index).get().asString(&userContext) {
                    return WTF.String(fromUTF8: "InvalidParameter;userContexts array must contain only strings")
                }

                guard let session else {
                    return WTF.String(fromUTF8: "InternalError")
                }
                if !session.isValidUserContext(userContext) {
                    return WTF.String(fromUTF8: "NoSuchUserContext")
                }
                userContextList.append(userContext.description)
            }
            userContexts = userContextList
        }

        let info = SwiftPreloadScriptInfo(
            functionDeclaration: functionDeclaration,
            arguments: optionalArguments,
            contexts: contexts,
            sandbox: optionalSandbox,
            userContexts: userContexts
        )
        preloadScripts.append((id: scriptID, info: info))

        outScriptHandle = WTF.String(fromUTF8: "preload-\(scriptID)")
        return WTF.String()
    }

    @used
    func removePreloadScript(_ script: consuming WTF.String) -> WTF.String {
        let scriptString = script.description
        guard scriptString.hasPrefix("preload-"),
            let idValue = parseUnsignedDecimal(scriptString.dropFirst(8)),
            isValidObjectIdentifier(idValue),
            let matchIndex = preloadScripts.firstIndex(where: { $0.id == idValue })
        else {
            return WTF.String(fromUTF8: "NoSuchScript")
        }

        preloadScripts.remove(at: matchIndex)
        return WTF.String()
    }

    @used
    func executePreloadScriptsForContext(
        _ browsingContext: consuming WTF.String,
        _ frameHandle: consuming WTF.String,
        _ session: WebKit.WebAutomationSession?
    ) {
        guard let session else {
            return
        }

        let contextString = browsingContext.description
        let scriptsSnapshot = preloadScripts
        for (_, scriptInfo) in scriptsSnapshot {
            switch scriptInfo.contexts {
            case .all:
                break
            case .specific(let contextList):
                if !contextList.contains(contextString) {
                    continue
                }
            }

            if let allowedUserContexts = scriptInfo.userContexts {
                let pageUserContextID = WebKit.BidiScriptAgentSupport.userContextIDForPageHandle(session, browsingContext)
                if pageUserContextID.isNull() || !allowedUserContexts.contains(pageUserContextID.description) {
                    continue
                }
            }

            // FIXME: Execute preload scripts in the sandbox realm specified by addPreloadScript. <https://webkit.org/b/305819>
            // FIXME: Create channels and remote references for preload script arguments in the target realm. <https://webkit.org/b/288057>

            let argumentsArray = WTF.JSONImpl.Array.create().get()
            if let arguments = scriptInfo.arguments {
                let argumentsBase = jsonArrayBase(arguments)
                for index in 0..<argumentsBase.length() {
                    var unusedUnsupported = false
                    var unusedHandle = false
                    let parsed = parseLocalValue(
                        argumentsBase.get(index).get(),
                        buildDeserialized: true,
                        usesUnsupportedType: &unusedUnsupported,
                        usesHandle: &unusedHandle
                    )
                    let value = parsed.valid ? (parsed.value ?? WTF.JSONImpl.Value.null().get()) : WTF.JSONImpl.Value.null().get()
                    WebKit.BidiScriptAgentSupport.pushJSONValue(argumentsArray, value)
                }
            }

            WebKit.BidiScriptAgentSupport.evaluatePreloadScript(
                session,
                browsingContext,
                frameHandle,
                scriptInfo.functionDeclaration,
                argumentsArray
            )
        }
    }

    @used
    func notifyRealmCreatedFromBrowsingContext(
        _ processID: UInt64,
        _ objectID: UInt64,
        _ frameID: UInt64,
        _ browsingContext: consuming WTF.String,
        _ topLevelContext: consuming WTF.String,
        _ isOriginOpaque: Bool,
        _ originString: consuming WTF.String,
        _ session: WebKit.WebAutomationSession?
    ) -> WebKit.BidiScriptAgentSupport.UInt64Vector {
        var outRemovedRealms = WebKit.BidiScriptAgentSupport.UInt64Vector()
        let key = RealmKey(processID: processID, objectID: objectID)
        let contextString = browsingContext.description
        let topLevelString = topLevelContext.description

        if let previousKey = browsingContextToRealmID[contextString], previousKey != key {
            destroyBrowsingContextRealm(previousKey, browsingContext: contextString, session: session, removedRealms: &outRemovedRealms)
        }

        browsingContextToRealmID[contextString] = key

        let realmInfo = SwiftRealmInfo(
            origin: isOriginOpaque ? "null" : originString.description,
            type: .Window,
            context: contextString,
            owners: [],
            associatedTopLevelContexts: [topLevelString],
            creationNotified: true,
            frameIdentifier: frameID
        )
        activeRealms[key] = realmInfo
        sendRealmCreatedEvent(key, realmInfo, session: session)
        return outRemovedRealms
    }

    @used
    func notifyRealmDestroyedFromBrowsingContext(
        _ processID: UInt64,
        _ objectID: UInt64,
        _ browsingContext: consuming WTF.String,
        _ session: WebKit.WebAutomationSession?
    ) -> WebKit.BidiScriptAgentSupport.UInt64Vector {
        var outRemovedRealms = WebKit.BidiScriptAgentSupport.UInt64Vector()
        destroyBrowsingContextRealm(
            RealmKey(processID: processID, objectID: objectID),
            browsingContext: browsingContext.description,
            session: session,
            removedRealms: &outRemovedRealms
        )
        return outRemovedRealms
    }

    @used
    func notifyRealmsDestroyedForProcess(
        _ processID: UInt64,
        _ session: WebKit.WebAutomationSession?
    ) -> WebKit.BidiScriptAgentSupport.UInt64Vector {
        var outRemovedRealms = WebKit.BidiScriptAgentSupport.UInt64Vector()
        let keys = activeRealms.keys.filter { $0.processID == processID }
        for key in keys {
            guard let realmInfo = activeRealms[key] else {
                continue
            }
            if realmInfo.type == .DedicatedWorker {
                removeDedicatedWorkerRealm(key, session: session, removedRealms: &outRemovedRealms)
                continue
            }
            if realmInfo.type == .Window, let context = realmInfo.context {
                destroyBrowsingContextRealm(key, browsingContext: context, session: session, removedRealms: &outRemovedRealms)
                continue
            }
            activeRealms.removeValue(forKey: key)
            recordRemovedRealm(key, into: &outRemovedRealms)
            sendRealmDestroyedEvent(key, realmInfo, session: session)
        }
        return outRemovedRealms
    }

    @used
    func notifyRealmCreatedFromWorker(
        _ workerIdentifier: consuming WTF.String,
        _ ownerFrameID: UInt64,
        _ processID: UInt64,
        _ objectID: UInt64,
        _ ownerProcessID: UInt64,
        _ ownerObjectID: UInt64,
        _ ownerBrowsingContext: consuming WTF.String,
        _ isOriginOpaque: Bool,
        _ originString: consuming WTF.String,
        _ session: WebKit.WebAutomationSession?
    ) -> Bool {
        let key = RealmKey(processID: processID, objectID: objectID)
        let ownerKey = RealmKey(processID: ownerProcessID, objectID: ownerObjectID)
        let workerIDString = workerIdentifier.description
        let ownerContextString = ownerBrowsingContext.description

        guard browsingContextToRealmID[ownerContextString] == ownerKey,
            let ownerRealm = activeRealms[ownerKey],
            ownerRealm.type == .Window,
            ownerRealm.context == ownerContextString,
            ownerRealm.frameIdentifier == ownerFrameID
        else {
            return false
        }

        if let existingWorker = dedicatedWorkerRealms[key] {
            guard existingWorker.workerIdentifier == workerIDString,
                existingWorker.ownerFrameIdentifier == ownerFrameID,
                existingWorker.ownerRealmIdentifier == ownerKey,
                existingWorker.ownerBrowsingContext == ownerContextString
            else {
                return false
            }
        } else {
            dedicatedWorkerRealms[key] = SwiftDedicatedWorkerRealmInfo(
                workerIdentifier: workerIDString,
                ownerFrameIdentifier: ownerFrameID,
                ownerRealmIdentifier: ownerKey,
                ownerBrowsingContext: ownerContextString
            )
        }

        if var existingActive = activeRealms[key] {
            if !existingActive.creationNotified {
                existingActive.creationNotified = true
                activeRealms[key] = existingActive
                sendRealmCreatedEvent(key, existingActive, session: session)
            }
            return true
        }

        let realmInfo = SwiftRealmInfo(
            origin: isOriginOpaque ? "null" : originString.description,
            type: .DedicatedWorker,
            context: nil,
            owners: [ownerKey],
            associatedTopLevelContexts: ownerRealm.associatedTopLevelContexts,
            creationNotified: true,
            frameIdentifier: nil
        )
        activeRealms[key] = realmInfo
        sendRealmCreatedEvent(key, realmInfo, session: session)
        return true
    }

    @used
    func notifyRealmDestroyedFromWorker(
        _ workerIdentifier: consuming WTF.String,
        _ ownerFrameID: UInt64,
        _ processID: UInt64,
        _ objectID: UInt64,
        _ ownerProcessID: UInt64,
        _ ownerObjectID: UInt64,
        _ session: WebKit.WebAutomationSession?
    ) -> WebKit.BidiScriptAgentSupport.UInt64Vector {
        var outRemovedRealms = WebKit.BidiScriptAgentSupport.UInt64Vector()
        let key = RealmKey(processID: processID, objectID: objectID)
        let ownerKey = RealmKey(processID: ownerProcessID, objectID: ownerObjectID)
        guard let workerInfo = dedicatedWorkerRealms[key],
            workerInfo.workerIdentifier == workerIdentifier.description,
            workerInfo.ownerFrameIdentifier == ownerFrameID,
            workerInfo.ownerRealmIdentifier == ownerKey
        else {
            return outRemovedRealms
        }
        removeDedicatedWorkerRealm(key, session: session, removedRealms: &outRemovedRealms)
        return outRemovedRealms
    }

    @used
    func removeDedicatedWorkerRealmsForBrowsingContext(
        _ browsingContext: consuming WTF.String,
        _ session: WebKit.WebAutomationSession?
    ) -> WebKit.BidiScriptAgentSupport.UInt64Vector {
        var outRemovedRealms = WebKit.BidiScriptAgentSupport.UInt64Vector()
        let contextString = browsingContext.description
        let matchingKeys = dedicatedWorkerRealms.compactMap { entry in
            entry.value.ownerBrowsingContext == contextString ? entry.key : nil
        }
        for key in matchingKeys {
            removeDedicatedWorkerRealm(key, session: session, removedRealms: &outRemovedRealms)
        }
        return outRemovedRealms
    }

    @used
    func dedicatedWorkerRealmMatches(
        _ processID: UInt64,
        _ objectID: UInt64,
        _ workerIdentifier: consuming WTF.String,
        _ ownerFrameID: UInt64,
        _ ownerProcessID: UInt64,
        _ ownerObjectID: UInt64
    ) -> Int8 {
        let key = RealmKey(processID: processID, objectID: objectID)
        guard let workerInfo = dedicatedWorkerRealms[key] else {
            return -1
        }
        let matches =
            workerInfo.workerIdentifier == workerIdentifier.description
            && workerInfo.ownerFrameIdentifier == ownerFrameID
            && workerInfo.ownerRealmIdentifier == RealmKey(processID: ownerProcessID, objectID: ownerObjectID)
        return matches ? 1 : 0
    }

    @used
    func realmIdentifierForBrowsingContext(
        _ browsingContext: consuming WTF.String,
        _ outProcessID: inout UInt64,
        _ outObjectID: inout UInt64
    ) -> Bool {
        guard let key = browsingContextToRealmID[browsingContext.description] else {
            return false
        }
        outProcessID = key.processID
        outObjectID = key.objectID
        return true
    }

    @used
    func emitEventsForActiveRealms(
        _ contextFilter: WebKit.BidiScriptAgentSupport.StringVector,
        _ session: WebKit.WebAutomationSession?
    ) {
        var filterSet = Set<Swift.String>()
        for index in 0..<contextFilter.size() {
            filterSet.insert(contextFilter[index].description)
        }

        let keys = Array(activeRealms.keys)
        for key in keys {
            guard var realmInfo = activeRealms[key] else {
                continue
            }
            if !filterSet.isEmpty && realmInfo.associatedTopLevelContexts.isDisjoint(with: filterSet) {
                continue
            }
            sendRealmCreatedEvent(key, realmInfo, session: session)
            realmInfo.creationNotified = true
            activeRealms[key] = realmInfo
        }
    }

    private func recordRemovedRealm(_ key: RealmKey, into outRemovedRealms: inout WebKit.BidiScriptAgentSupport.UInt64Vector) {
        outRemovedRealms.append(consuming: numericCast(key.processID))
        outRemovedRealms.append(consuming: numericCast(key.objectID))
    }

    private func destroyBrowsingContextRealm(
        _ key: RealmKey,
        browsingContext: Swift.String,
        session: WebKit.WebAutomationSession?,
        removedRealms: inout WebKit.BidiScriptAgentSupport.UInt64Vector
    ) {
        guard let realmInfo = activeRealms[key], realmInfo.type == .Window, realmInfo.context == browsingContext else {
            return
        }

        let workerKeys = dedicatedWorkerRealms.compactMap { entry in
            entry.value.ownerRealmIdentifier == key ? entry.key : nil
        }
        for workerKey in workerKeys {
            removeDedicatedWorkerRealm(workerKey, session: session, removedRealms: &removedRealms)
        }

        activeRealms.removeValue(forKey: key)
        recordRemovedRealm(key, into: &removedRealms)

        if browsingContextToRealmID[browsingContext] == key {
            browsingContextToRealmID.removeValue(forKey: browsingContext)
        }

        sendRealmDestroyedEvent(key, realmInfo, session: session)
    }

    private func removeDedicatedWorkerRealm(
        _ key: RealmKey,
        session: WebKit.WebAutomationSession?,
        removedRealms: inout WebKit.BidiScriptAgentSupport.UInt64Vector
    ) {
        guard dedicatedWorkerRealms.removeValue(forKey: key) != nil else {
            return
        }
        guard let realmInfo = activeRealms.removeValue(forKey: key) else {
            return
        }
        recordRemovedRealm(key, into: &removedRealms)
        sendRealmDestroyedEvent(key, realmInfo, session: session)
    }

    private func sendRealmCreatedEvent(
        _ key: RealmKey,
        _ realmInfo: SwiftRealmInfo,
        session: WebKit.WebAutomationSession?
    ) {
        guard let session else {
            return
        }
        WebKit.BidiScriptAgentSupport.emitRealmCreatedEvent(
            session,
            WTF.String(fromUTF8: key.protocolString),
            WTF.String(fromUTF8: realmInfo.origin),
            realmInfo.type,
            realmInfo.context.map { WTF.String(fromUTF8: $0) } ?? WTF.String(),
            makeStringVector(realmInfo.owners.map(\.protocolString)),
            makeStringVector(Array(realmInfo.associatedTopLevelContexts))
        )
    }

    private func sendRealmDestroyedEvent(
        _ key: RealmKey,
        _ realmInfo: SwiftRealmInfo,
        session: WebKit.WebAutomationSession?
    ) {
        guard let session else {
            return
        }
        WebKit.BidiScriptAgentSupport.emitRealmDestroyedEvent(
            session,
            WTF.String(fromUTF8: key.protocolString),
            makeStringVector(Array(realmInfo.associatedTopLevelContexts))
        )
    }
}

#endif
