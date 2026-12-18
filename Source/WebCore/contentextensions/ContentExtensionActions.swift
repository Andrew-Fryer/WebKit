// Copyright (C) 2015-2021 Apple Inc. All rights reserved.
// Copyright (C) 2021 Apple Inc. All rights reserved.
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

extension ContentRuleListAction {
    /// A modify-headers action: the operations on the headers of a matched load's request and response.
    struct ModifyHeaders: Hashable {
        enum Operation: Hashable {
            case append(header: ContentRuleListString, value: ContentRuleListString)
            case set(header: ContentRuleListString, value: ContentRuleListString)
            case remove(header: ContentRuleListString)
        }

        var requestHeaders: [Operation]
        var responseHeaders: [Operation]
        var priority: UInt32
    }

    /// A redirect action: where a matched load goes instead.
    struct Redirect: Hashable {
        enum Target: Hashable {
            case extensionPath(ContentRuleListString)
            case regexSubstitution(substitution: ContentRuleListString, regexFilter: ContentRuleListString)
            case urlTransform(URLTransform)
            case url(ContentRuleListString)
        }

        /// The URL components a redirect replaces; a nil component is left as it is.
        struct URLTransform: Hashable {
            enum Query: Hashable {
                case string(ContentRuleListString)
                case transform(QueryTransform)
            }

            /// How a redirect changes the URL's port.
            enum PortChange: Hashable {
                case set(UInt16)
                case remove
            }

            var fragment: ContentRuleListString?
            var host: ContentRuleListString?
            var password: ContentRuleListString?
            var path: ContentRuleListString?
            var port: PortChange?
            var query: Query?
            var scheme: ContentRuleListString?
            var username: ContentRuleListString?
        }

        struct QueryTransform: Hashable {
            struct KeyValue: Hashable {
                var key: ContentRuleListString
                var replaceOnly: Bool
                var value: ContentRuleListString
            }

            var addOrReplaceParameters: [KeyValue] = []
            var removeParameters: [ContentRuleListString] = []
        }

        var target: Target
        var priority: UInt32
    }
}

// MARK: Serialization

/// An action's kind: its index in the C++ `ActionData` variant, the first byte of its serialized form.
enum ContentRuleListActionKind: UInt8 {
    case blockLoad
    case blockCookies
    case cssDisplayNoneSelector
    case notify
    case ignorePreviousRules
    case ignoreFollowingRules
    case makeHTTPS
    case modifyHeaders
    case redirect
    case reportIdentifier
}

extension ContentRuleListAction {
    var kind: ContentRuleListActionKind {
        switch self {
        case .blockLoad: .blockLoad
        case .blockCookies: .blockCookies
        case .cssDisplayNoneSelector: .cssDisplayNoneSelector
        case .notify: .notify
        case .ignorePreviousRules: .ignorePreviousRules
        case .ignoreFollowingRules: .ignoreFollowingRules
        case .makeHTTPS: .makeHTTPS
        case .modifyHeaders: .modifyHeaders
        case .redirect: .redirect
        case .reportIdentifier: .reportIdentifier
        }
    }

    /// The first byte of the action's serialized form.
    var serializedIndex: UInt8 {
        kind.rawValue
    }

    /// Appends what follows the index byte in the action's serialized form.
    func serializeMetadata(into actions: inout ByteVector) {
        switch self {
        case .blockLoad, .blockCookies, .ignorePreviousRules, .ignoreFollowingRules, .makeHTTPS:
            break
        case .cssDisplayNoneSelector(let string), .notify(let string):
            Self.serialize(string, into: &actions)
        case .modifyHeaders(let modifyHeaders):
            modifyHeaders.serialize(into: &actions)
        case .redirect(let redirect):
            redirect.serialize(into: &actions)
        case .reportIdentifier(let rulesetIdentifier, let identifier):
            SerializedActionBytes.append(identifier.bitPattern, into: &actions)
            Self.serialize(rulesetIdentifier, into: &actions)
        }
    }

    /// Appends a string as its UTF-8 length plus 4 and its UTF-8 bytes.
    static func serialize(_ string: ContentRuleListString, into actions: inout ByteVector) {
        let utf8 = string.utf8
        SerializedActionBytes.appendLength(4 + utf8.count, into: &actions)
        actions.append(contentsOf: utf8.span)
    }
}

extension ContentRuleListAction.ModifyHeaders {
    func serialize(into actions: inout ByteVector) {
        let beginIndex = actions.count
        SerializedActionBytes.appendLength(0, into: &actions)
        SerializedActionBytes.append(priority, into: &actions)
        let requestHeadersLengthIndex = actions.count
        SerializedActionBytes.appendLength(0, into: &actions)
        for operation in requestHeaders {
            operation.serialize(into: &actions)
        }
        SerializedActionBytes.writeLength(from: requestHeadersLengthIndex, in: &actions)
        for operation in responseHeaders {
            operation.serialize(into: &actions)
        }
        SerializedActionBytes.writeLength(from: beginIndex, in: &actions)
    }
}

extension ContentRuleListAction.ModifyHeaders.Operation {
    /// The operation's index in the C++ `OperationVariant`.
    var serializedIndex: UInt8 {
        switch self {
        case .append: 0
        case .set: 1
        case .remove: 2
        }
    }

    func serialize(into actions: inout ByteVector) {
        let beginIndex = actions.count
        SerializedActionBytes.appendLength(0, into: &actions)
        actions.append(serializedIndex)
        switch self {
        case .remove(let header):
            actions.append(contentsOf: header.utf8.span)
        case .append(let header, let value), .set(let header, let value):
            let valueUTF8 = value.utf8
            SerializedActionBytes.appendLength(valueUTF8.count, into: &actions)
            actions.append(contentsOf: header.utf8.span)
            actions.append(contentsOf: valueUTF8.span)
        }
        SerializedActionBytes.writeLength(from: beginIndex, in: &actions)
    }
}

extension ContentRuleListAction.Redirect {
    func serialize(into actions: inout ByteVector) {
        let beginIndex = actions.count
        SerializedActionBytes.appendLength(0, into: &actions)
        SerializedActionBytes.append(priority, into: &actions)
        actions.append(target.serializedIndex)
        switch target {
        case .extensionPath(let string), .url(let string):
            actions.append(contentsOf: string.utf8.span)
        case .regexSubstitution(let substitution, let regexFilter):
            let substitutionUTF8 = substitution.utf8
            let regexFilterUTF8 = regexFilter.utf8
            SerializedActionBytes.appendLength(substitutionUTF8.count, into: &actions)
            SerializedActionBytes.appendLength(regexFilterUTF8.count, into: &actions)
            actions.append(contentsOf: substitutionUTF8.span)
            actions.append(contentsOf: regexFilterUTF8.span)
        case .urlTransform(let transform):
            transform.serialize(into: &actions)
        }
        SerializedActionBytes.writeLength(from: beginIndex, in: &actions)
    }
}

extension ContentRuleListAction.Redirect.Target {
    /// The target's index in the C++ `ActionVariant`.
    var serializedIndex: UInt8 {
        switch self {
        case .extensionPath: 0
        case .regexSubstitution: 1
        case .urlTransform: 2
        case .url: 3
        }
    }
}

extension ContentRuleListAction.Redirect.URLTransform {
    func serialize(into actions: inout ByteVector) {
        let beginIndex = actions.count
        SerializedActionBytes.appendLength(0, into: &actions)
        actions.append(
            (fragment != nil ? 1 << 7 : 0)
                | (host != nil ? 1 << 6 : 0)
                | (password != nil ? 1 << 5 : 0)
                | (path != nil ? 1 << 4 : 0)
                | (port != nil ? 1 << 3 : 0)
                | (scheme != nil ? 1 << 2 : 0)
                | (username != nil ? 1 << 1 : 0)
                | (query != nil ? 1 << 0 : 0)
        )
        SerializedActionBytes.appendLengthAndUTF8IfPresent(fragment, into: &actions)
        SerializedActionBytes.appendLengthAndUTF8IfPresent(host, into: &actions)
        SerializedActionBytes.appendLengthAndUTF8IfPresent(password, into: &actions)
        SerializedActionBytes.appendLengthAndUTF8IfPresent(path, into: &actions)
        SerializedActionBytes.appendLengthAndUTF8IfPresent(scheme, into: &actions)
        SerializedActionBytes.appendLengthAndUTF8IfPresent(username, into: &actions)
        switch port {
        case .set(let port):
            actions.append(1)
            actions.append(UInt8(truncatingIfNeeded: port))
            actions.append(UInt8(truncatingIfNeeded: port >> 8))
        case .remove:
            actions.append(0)
        case nil:
            break
        }
        switch query {
        case .string(let string):
            actions.append(0)
            SerializedActionBytes.appendLengthAndUTF8(string, into: &actions)
        case .transform(let transform):
            actions.append(1)
            transform.serialize(into: &actions)
        case nil:
            break
        }
        SerializedActionBytes.writeLength(from: beginIndex, in: &actions)
    }
}

extension ContentRuleListAction.Redirect.QueryTransform {
    func serialize(into actions: inout ByteVector) {
        let beginIndex = actions.count
        SerializedActionBytes.appendLength(0, into: &actions)
        let keyValueBeginIndex = actions.count
        SerializedActionBytes.appendLength(0, into: &actions)
        for keyValue in addOrReplaceParameters {
            keyValue.serialize(into: &actions)
        }
        SerializedActionBytes.writeLength(from: keyValueBeginIndex, in: &actions)
        for parameter in removeParameters {
            SerializedActionBytes.appendLengthAndUTF8(parameter, into: &actions)
        }
        SerializedActionBytes.writeLength(from: beginIndex, in: &actions)
    }
}

extension ContentRuleListAction.Redirect.QueryTransform.KeyValue {
    private static let headerLength = 4 + 4 + 1

    func serialize(into actions: inout ByteVector) {
        // FIXME: All these allocations and copies aren't strictly necessary.
        // We would need a way to query exactly what the UTF-8 encoded length would be to remove them, though.
        let keyUTF8 = key.utf8
        let valueUTF8 = value.utf8
        SerializedActionBytes.appendLength(Self.headerLength + keyUTF8.count + valueUTF8.count, into: &actions)
        SerializedActionBytes.appendLength(keyUTF8.count, into: &actions)
        actions.append(replaceOnly ? 1 : 0)
        actions.append(contentsOf: keyUTF8.span)
        actions.append(contentsOf: valueUTF8.span)
    }

    init(_ span: Span<UInt8>) {
        // FIXME: Using null terminated strings would reduce the binary size considerably.
        // We would need to disallow null strings when parsing, though.
        precondition(span.count >= Self.headerLength)
        let serializedLength = SerializedActionBytes.length(in: span, at: 0)
        let keyLength = SerializedActionBytes.length(in: span, at: 4)
        replaceOnly = span[8] != 0
        key = SerializedActionBytes.string(in: span, at: Self.headerLength, length: keyLength) ?? ContentRuleListString(codeUnits: [])
        value =
            SerializedActionBytes.string(
                in: span,
                at: Self.headerLength + keyLength,
                length: serializedLength - Self.headerLength - keyLength
            ) ?? ContentRuleListString(codeUnits: [])
    }
}

/// Little-endian integers and UTF-8 strings in serialized actions.
private enum SerializedActionBytes {
    static func append<Value: FixedWidthInteger>(_ value: Value, into actions: inout ByteVector) {
        for byteIndex in 0..<(Value.bitWidth / 8) {
            actions.append(UInt8(truncatingIfNeeded: value >> (8 * byteIndex)))
        }
    }

    static func appendLength(_ length: Int, into actions: inout ByteVector) {
        append(UInt32(length), into: &actions)
    }

    static func appendLengthAndUTF8(_ string: ContentRuleListString, into actions: inout ByteVector) {
        let utf8 = string.utf8
        appendLength(utf8.count, into: &actions)
        actions.append(contentsOf: utf8.span)
    }

    static func appendLengthAndUTF8IfPresent(_ string: ContentRuleListString?, into actions: inout ByteVector) {
        if let string {
            appendLengthAndUTF8(string, into: &actions)
        }
    }

    /// Writes the length of what was appended since `beginIndex` over the zero length appended there.
    static func writeLength(from beginIndex: Int, in actions: inout ByteVector) {
        let length = UInt32(actions.count - beginIndex)
        var bytes = actions.mutableSpan
        for byteIndex in 0..<4 {
            precondition(bytes[beginIndex + byteIndex] == 0)
            bytes[beginIndex + byteIndex] = UInt8(truncatingIfNeeded: length >> (8 * byteIndex))
        }
    }

    static func load<Value: FixedWidthInteger>(_: Value.Type, from span: Span<UInt8>) -> Value {
        var value: Value = 0
        for byteIndex in 0..<(Value.bitWidth / 8) {
            value |= Value(span[byteIndex]) << (8 * byteIndex)
        }
        return value
    }

    static func length(in span: Span<UInt8>, at offset: Int) -> Int {
        Int(load(UInt32.self, from: span.extracting(droppingFirst: offset)))
    }

    /// The string of `length` UTF-8 bytes at `offset`, or nil if they are not UTF-8.
    static func string(in span: Span<UInt8>, at offset: Int, length: Int) -> ContentRuleListString? {
        let utf8 = span.extracting(offset..<offset + length)
        // Most strings are ASCII, whose bytes are their code units.
        var codeUnits: [UInt16] = []
        codeUnits.reserveCapacity(utf8.count)
        for index in utf8.indices {
            guard utf8[index] < 0x80 else {
                return nonASCIIString(utf8)
            }
            codeUnits.append(UInt16(utf8[index]))
        }
        return ContentRuleListString(codeUnits: codeUnits)
    }

    private static func nonASCIIString(_ utf8: Span<UInt8>) -> ContentRuleListString? {
        var bytes: [UInt8] = []
        bytes.reserveCapacity(utf8.count)
        for index in utf8.indices {
            bytes.append(utf8[index])
        }
        // Valid UTF-8 has no lone surrogates, so its code units are the same through Swift.String.
        return Swift.String(validating: bytes, as: Unicode.UTF8.self).map { ContentRuleListString(codeUnits: Array($0.utf16)) }
    }

    /// A string serialized after its UTF-8 length, which `progress` moves past.
    static func lengthAndString(in span: Span<UInt8>, progress: inout Int) -> ContentRuleListString? {
        let length = length(in: span, at: progress)
        let string = string(in: span, at: progress + 4, length: length)
        progress += 4 + length
        return string
    }
}

// MARK: Deserialization

/// An action read back from a rule list's serialized actions, with the location it was read from.
struct DeserializedContentRuleListAction {
    let actionID: UInt32
    let action: ContentRuleListAction

    init(_ serializedActions: Span<UInt8>, location: UInt32) {
        precondition(Int(location) < serializedActions.count)
        let metadata = serializedActions.extracting(Int(location) + 1..<serializedActions.count)
        actionID = location
        action =
            switch ContentRuleListActionKind(rawValue: serializedActions[Int(location)]) {
            case .blockCookies: .blockCookies
            case .cssDisplayNoneSelector: .cssDisplayNoneSelector(Self.deserializeString(metadata))
            case .notify: .notify(Self.deserializeString(metadata))
            case .ignorePreviousRules: .ignorePreviousRules
            case .ignoreFollowingRules: .ignoreFollowingRules
            case .makeHTTPS: .makeHTTPS
            case .modifyHeaders: .modifyHeaders(ContentRuleListAction.ModifyHeaders(metadata))
            case .redirect: .redirect(ContentRuleListAction.Redirect(metadata))
            case .reportIdentifier:
                .reportIdentifier(
                    rulesetIdentifier: Self.deserializeString(metadata.extracting(droppingFirst: 8)),
                    identifier: Double(bitPattern: SerializedActionBytes.load(UInt64.self, from: metadata))
                )
            case .blockLoad, nil: .blockLoad
            }
    }

    /// The length of the serialized action at `location`, its index byte included.
    static func serializedLength(_ serializedActions: Span<UInt8>, location: UInt32) -> Int {
        precondition(Int(location) < serializedActions.count)
        let metadata = serializedActions.extracting(Int(location) + 1..<serializedActions.count)
        return 1
            + {
                switch ContentRuleListActionKind(rawValue: serializedActions[Int(location)]) {
                case .cssDisplayNoneSelector, .notify, .modifyHeaders, .redirect:
                    SerializedActionBytes.length(in: metadata, at: 0)
                case .reportIdentifier: 8 + SerializedActionBytes.length(in: metadata, at: 8)
                default: 0
                }
            }()
    }

    private static func deserializeString(_ span: Span<UInt8>) -> ContentRuleListString {
        SerializedActionBytes.string(in: span, at: 4, length: SerializedActionBytes.length(in: span, at: 0) - 4)
            ?? ContentRuleListString(codeUnits: [])
    }
}

extension ContentRuleListAction.ModifyHeaders {
    init(_ span: Span<UInt8>) {
        let serializedLength = SerializedActionBytes.length(in: span, at: 0)
        priority = SerializedActionBytes.load(UInt32.self, from: span.extracting(droppingFirst: 4))
        let requestHeadersEnd = SerializedActionBytes.length(in: span, at: 8) + 8
        var progress = 12
        requestHeaders = []
        while progress < requestHeadersEnd {
            let operation = span.extracting(droppingFirst: progress)
            progress += SerializedActionBytes.length(in: operation, at: 0)
            requestHeaders.append(Operation(operation))
        }
        precondition(progress == requestHeadersEnd)
        responseHeaders = []
        while progress < serializedLength {
            let operation = span.extracting(droppingFirst: progress)
            progress += SerializedActionBytes.length(in: operation, at: 0)
            responseHeaders.append(Operation(operation))
        }
    }
}

extension ContentRuleListAction.ModifyHeaders.Operation {
    init(_ span: Span<UInt8>) {
        let headerSize = 4 + 1
        precondition(span.count >= headerSize)
        let serializedLength = SerializedActionBytes.length(in: span, at: 0)
        let index = span[4]
        if index == 2 {
            self = .remove(header: Self.string(in: span, at: headerSize, length: serializedLength - headerSize))
            return
        }
        precondition(index < 2)
        let valueLength = SerializedActionBytes.length(in: span, at: headerSize)
        let headerLength = serializedLength - headerSize - valueLength - 4
        let header = Self.string(in: span, at: headerSize + 4, length: headerLength)
        let value = Self.string(in: span, at: headerSize + 4 + headerLength, length: valueLength)
        self = index == 0 ? .append(header: header, value: value) : .set(header: header, value: value)
    }

    private static func string(in span: Span<UInt8>, at offset: Int, length: Int) -> ContentRuleListString {
        SerializedActionBytes.string(in: span, at: offset, length: length) ?? ContentRuleListString(codeUnits: [])
    }
}

extension ContentRuleListAction.Redirect {
    init(_ span: Span<UInt8>) {
        let headerSize = 4 + 4 + 1
        let stringLength = SerializedActionBytes.length(in: span, at: 0) - headerSize
        precondition(span.count >= headerSize)
        priority = SerializedActionBytes.load(UInt32.self, from: span.extracting(droppingFirst: 4))
        let empty = ContentRuleListString(codeUnits: [])
        switch span[8] {
        case 0:
            target = .extensionPath(SerializedActionBytes.string(in: span, at: headerSize, length: stringLength) ?? empty)
        case 1:
            let substitutionLength = SerializedActionBytes.length(in: span, at: headerSize)
            let regexFilterLength = SerializedActionBytes.length(in: span, at: headerSize + 4)
            target = .regexSubstitution(
                substitution: SerializedActionBytes.string(in: span, at: headerSize + 8, length: substitutionLength) ?? empty,
                regexFilter: SerializedActionBytes.string(
                    in: span,
                    at: headerSize + 8 + substitutionLength,
                    length: regexFilterLength
                ) ?? empty
            )
        case 2:
            target = .urlTransform(URLTransform(span.extracting(droppingFirst: headerSize)))
        case 3:
            target = .url(SerializedActionBytes.string(in: span, at: headerSize, length: stringLength) ?? empty)
        default:
            preconditionFailure("Unknown redirect action type")
        }
    }
}

extension ContentRuleListAction.Redirect.URLTransform {
    init(_ span: Span<UInt8>) {
        let headerLength = 4 + 1
        precondition(span.count >= headerLength)
        let flags = span[4]
        var progress = headerLength
        func has(_ bit: UInt8) -> Bool {
            flags & 1 << bit != 0
        }
        fragment = has(7) ? SerializedActionBytes.lengthAndString(in: span, progress: &progress) : nil
        host = has(6) ? SerializedActionBytes.lengthAndString(in: span, progress: &progress) : nil
        password = has(5) ? SerializedActionBytes.lengthAndString(in: span, progress: &progress) : nil
        path = has(4) ? SerializedActionBytes.lengthAndString(in: span, progress: &progress) : nil
        scheme = has(2) ? SerializedActionBytes.lengthAndString(in: span, progress: &progress) : nil
        username = has(1) ? SerializedActionBytes.lengthAndString(in: span, progress: &progress) : nil
        port = nil
        if has(3) {
            let hasValue = span[progress] != 0
            progress += 1
            if hasValue {
                precondition(span.count > progress + 1)
                port = .set(UInt16(span[progress]) | UInt16(span[progress + 1]) << 8)
                progress += 2
            } else {
                port = .remove
            }
        }
        query = nil
        if has(0) {
            precondition(span.count > progress)
            let variantIndex = span[progress]
            progress += 1
            switch variantIndex {
            case 0:
                query = SerializedActionBytes.lengthAndString(in: span, progress: &progress).map { .string($0) }
            case 1:
                query = .transform(ContentRuleListAction.Redirect.QueryTransform(span.extracting(droppingFirst: progress)))
            default:
                preconditionFailure("Unknown query transform type")
            }
        }
    }
}

extension ContentRuleListAction.Redirect.QueryTransform {
    init(_ span: Span<UInt8>) {
        let serializedLength = SerializedActionBytes.length(in: span, at: 0)
        let keyValuesSerializedLength = SerializedActionBytes.length(in: span, at: 4)
        var keyValuesProgress = 4
        while keyValuesProgress < keyValuesSerializedLength {
            let keyValue = span.extracting(droppingFirst: 4 + keyValuesProgress)
            keyValuesProgress += SerializedActionBytes.length(in: keyValue, at: 0)
            addOrReplaceParameters.append(KeyValue(keyValue))
        }
        precondition(keyValuesProgress == keyValuesSerializedLength)

        var stringsProgress = 4 + keyValuesProgress
        while stringsProgress < serializedLength {
            removeParameters.append(
                SerializedActionBytes.lengthAndString(in: span, progress: &stringsProgress) ?? ContentRuleListString(codeUnits: [])
            )
        }
    }
}
