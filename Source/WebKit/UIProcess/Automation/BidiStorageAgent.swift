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

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private let maxSafeInteger = 9_007_199_254_740_991.0

// MARK: Cookies

// WebKit stores the Domain attribute of a domain cookie with a leading dot. The stored cookie's
// domain in https://httpwg.org/specs/rfc6265.html#storage-model has none.
private func isDomainCookie(_ domain: WTF.String) -> Bool {
    domain.utf16Units.first == 0x2E
}

private func domainForCookie(_ domain: WTF.String) -> WTF.String {
    let units = domain.utf16Units
    if units.first == 0x2E {
        return WTF.String(utf16Units: Array(units.dropFirst()))
    }
    return domain
}

private func utf8BytesForString(_ string: WTF.String) -> [UInt8] {
    let units = string.utf16Units
    var bytes: [UInt8] = []
    bytes.reserveCapacity(units.count)

    var index = 0
    while index < units.count {
        let unit = units[index]
        if unit < 0x80 {
            bytes.append(UInt8(unit))
            index += 1
        } else if unit < 0x800 {
            bytes.append(UInt8(0xC0 | (unit >> 6)))
            bytes.append(UInt8(0x80 | (unit & 0x3F)))
            index += 1
        } else if unit >= 0xD800 && unit <= 0xDBFF, index + 1 < units.count {
            let low = units[index + 1]
            if low >= 0xDC00 && low <= 0xDFFF {
                let scalar = 0x10000 + ((UInt32(unit - 0xD800) << 10) | UInt32(low - 0xDC00))
                bytes.append(UInt8(0xF0 | (scalar >> 18)))
                bytes.append(UInt8(0x80 | ((scalar >> 12) & 0x3F)))
                bytes.append(UInt8(0x80 | ((scalar >> 6) & 0x3F)))
                bytes.append(UInt8(0x80 | (scalar & 0x3F)))
                index += 2
            } else {
                // Unpaired high surrogate -> U+FFFD.
                bytes.append(contentsOf: [0xEF, 0xBF, 0xBD])
                index += 1
            }
        } else if unit >= 0xD800 && unit <= 0xDFFF {
            // Unpaired surrogate -> U+FFFD.
            bytes.append(contentsOf: [0xEF, 0xBF, 0xBD])
            index += 1
        } else {
            bytes.append(UInt8(0xE0 | (unit >> 12)))
            bytes.append(UInt8(0x80 | ((unit >> 6) & 0x3F)))
            bytes.append(UInt8(0x80 | (unit & 0x3F)))
            index += 1
        }
    }

    return bytes
}

// The byte length of the cookie as it would appear in a Cookie header. Like other implementations
// and the WPT tests, this counts the name and the value but not the "=" between them.
private func sizeForCookie(_ cookie: WebCore.Cookie) -> UInt64 {
    UInt64(utf8BytesForString(cookie.name).count + utf8BytesForString(cookie.value).count)
}

private func sameSiteForCookie(_ cookie: WebCore.Cookie) -> Inspector.`Protocol`.BidiStorage.CookieSameSitePolicy {
    switch cookie.sameSite {
    case .None:
        return .None
    case .Lax:
        return .Lax
    case .Strict:
        return .Strict
    @unknown default:
        return .None
    }
}

// WebCore::Cookie::expires is in milliseconds since the epoch; network.Cookie's expiry is in seconds.
private func expiryForCookie(_ cookie: WebCore.Cookie) -> UInt64? {
    if cookie.session {
        return nil
    }
    guard let expires = Optional(fromCxx: cookie.expires), expires.isFinite, expires >= 0 else {
        return nil
    }
    return UInt64(expires / 1000.0)
}

private func isASCIIWhitespace(_ unit: UInt16) -> Bool {
    unit == 0x20 || unit == 0x09 || unit == 0x0A || unit == 0x0C || unit == 0x0D
}

private func decodeBase64Character(_ unit: UInt16) -> UInt8? {
    if unit >= 0x41 && unit <= 0x5A {
        return UInt8(unit - 0x41)
    }
    if unit >= 0x61 && unit <= 0x7A {
        return UInt8(unit - 0x61 + 26)
    }
    if unit >= 0x30 && unit <= 0x39 {
        return UInt8(unit - 0x30 + 52)
    }
    if unit == 0x2B {
        return 62
    }
    if unit == 0x2F {
        return 63
    }
    return nil
}

// https://infra.spec.whatwg.org/#forgiving-base64-decode, as for atob().
private func forgivingBase64Decode(_ input: WTF.String) -> [UInt8]? {
    let units = input.utf16Units
    if units.isEmpty {
        return []
    }

    var decoded: [UInt8] = []
    decoded.reserveCapacity(units.count)
    var equalsSignCount = 0

    for unit in units {
        if unit == 0x3D {
            equalsSignCount += 1
            if equalsSignCount > 2 {
                return nil
            }
        } else if let value = decodeBase64Character(unit) {
            if equalsSignCount > 0 {
                return nil
            }
            decoded.append(value)
        } else if !isASCIIWhitespace(unit) {
            return nil
        }
    }

    if decoded.isEmpty {
        return equalsSignCount > 0 ? nil : []
    }

    if equalsSignCount > 0 && (decoded.count + equalsSignCount) % 4 != 0 {
        return nil
    }

    if decoded.count % 4 == 1 {
        return nil
    }

    let outputLength = decoded.count - (decoded.count + 3) / 4
    if outputLength == 0 {
        return nil
    }

    var result: [UInt8] = []
    result.reserveCapacity(outputLength)
    var sourceIndex = 0
    while result.count + 2 < outputLength {
        let a = decoded[sourceIndex]
        let b = decoded[sourceIndex + 1]
        let c = decoded[sourceIndex + 2]
        let d = decoded[sourceIndex + 3]
        result.append((a << 2) | (b >> 4))
        result.append((b << 4) | (c >> 2))
        result.append((c << 6) | d)
        sourceIndex += 4
    }

    if result.count < outputLength {
        result.append((decoded[sourceIndex] << 2) | (decoded[sourceIndex + 1] >> 4))
    }
    if result.count < outputLength {
        result.append((decoded[sourceIndex + 1] << 4) | (decoded[sourceIndex + 2] >> 2))
    }

    return result
}

// MARK: Cookie filters

private func stringMember(_ object: WTF.JSONImpl.Object, name: Swift.String, isInvalid: inout Bool) -> WTF.String? {
    guard let value = object.getValue(WTF.String(fromUTF8: name)).get() else {
        return nil
    }
    var string = WTF.String()
    if !value.asString(&string) || string.isNull() {
        isInvalid = true
        return nil
    }
    return string
}

private func booleanMember(_ object: WTF.JSONImpl.Object, name: Swift.String, isInvalid: inout Bool) -> Bool? {
    guard let value = object.getValue(WTF.String(fromUTF8: name)).get() else {
        return nil
    }
    guard let boolean = Optional(fromCxx: value.asBoolean()) else {
        isInvalid = true
        return nil
    }
    return boolean
}

// A js-uint: an integer from 0 to 2^53 - 1.
private func unsignedIntegerMember(_ object: WTF.JSONImpl.Object, name: Swift.String, isInvalid: inout Bool) -> UInt64? {
    guard let value = object.getValue(WTF.String(fromUTF8: name)).get() else {
        return nil
    }
    let type = value.type()
    guard type == .Double || type == .Integer else {
        isInvalid = true
        return nil
    }
    var number = 0.0
    guard value.asDouble(&number), number.rounded(.towardZero) == number, number >= 0, number <= maxSafeInteger else {
        isInvalid = true
        return nil
    }
    return UInt64(number)
}

private func parseSameSitePolicy(_ string: Swift.String) -> Inspector.`Protocol`.BidiStorage.CookieSameSitePolicy? {
    switch string {
    case "strict":
        return .Strict
    case "lax":
        return .Lax
    case "none":
        return .None
    case "default":
        return .Default
    default:
        return nil
    }
}

private func asciiLowercase(_ unit: UInt16) -> UInt16 {
    (unit >= 0x41 && unit <= 0x5A) ? (unit + 0x20) : unit
}

private func equalIgnoringASCIICase(_ lhs: [UInt16], _ rhs: [UInt16]) -> Bool {
    guard lhs.count == rhs.count else {
        return false
    }
    for index in 0..<lhs.count where asciiLowercase(lhs[index]) != asciiLowercase(rhs[index]) {
        return false
    }
    return true
}

private func endsWithIgnoringASCIICase(_ units: [UInt16], suffix: [UInt16]) -> Bool {
    guard units.count >= suffix.count else {
        return false
    }
    let offset = units.count - suffix.count
    for index in 0..<suffix.count where asciiLowercase(units[offset + index]) != asciiLowercase(suffix[index]) {
        return false
    }
    return true
}

@_expose(Cxx)
@used
func bidiStorageSerializeCookieFields(_ cookie: consuming WebCore.Cookie) -> WebKit.BidiStorageAgentSupport.SerializedCookieFields {
    var fields = WebKit.BidiStorageAgentSupport.SerializedCookieFields()
    fields.domain = domainForCookie(cookie.domain)
    fields.size = Int32(min(sizeForCookie(cookie), UInt64(Int32.max)))
    fields.sameSite = sameSiteForCookie(cookie)
    if let expiry = expiryForCookie(cookie) {
        fields.expiry = .init(Double(expiry))
    }
    return fields
}

@_expose(Cxx)
@used
func bidiCookieFilterFromProtocol(
    _ protocolFilter: WTF.JSONImpl.Object?
) -> WebKit.BidiStorageAgentSupport.CookieFilterResult {
    var result = WebKit.BidiStorageAgentSupport.CookieFilterResult()
    guard let protocolFilter else {
        return result
    }

    var isInvalid = false
    let name = stringMember(protocolFilter, name: "name", isInvalid: &isInvalid)
    let domain = stringMember(protocolFilter, name: "domain", isInvalid: &isInvalid)
    let path = stringMember(protocolFilter, name: "path", isInvalid: &isInvalid)
    let size = unsignedIntegerMember(protocolFilter, name: "size", isInvalid: &isInvalid)
    let httpOnly = booleanMember(protocolFilter, name: "httpOnly", isInvalid: &isInvalid)
    let secure = booleanMember(protocolFilter, name: "secure", isInvalid: &isInvalid)
    let expiry = unsignedIntegerMember(protocolFilter, name: "expiry", isInvalid: &isInvalid)
    if isInvalid {
        result.error = WTF.String(fromUTF8: "InvalidParameter")
        return result
    }

    if let name {
        result.filter.name = .init(name)
    }
    if let domain {
        result.filter.domain = .init(domain)
    }
    if let path {
        result.filter.path = .init(path)
    }
    if let size {
        result.filter.size = .init(numericCast(size))
    }
    if let httpOnly {
        result.filter.httpOnly = .init(httpOnly)
    }
    if let secure {
        result.filter.secure = .init(secure)
    }
    if let expiry {
        result.filter.expiry = .init(numericCast(expiry))
    }

    if let sameSiteString = stringMember(protocolFilter, name: "sameSite", isInvalid: &isInvalid) {
        if isInvalid {
            result.error = WTF.String(fromUTF8: "InvalidParameter")
            return result
        }
        guard let sameSite = parseSameSitePolicy(sameSiteString.description) else {
            result.error = WTF.String(fromUTF8: "InvalidParameter")
            return result
        }
        result.filter.sameSite = .init(sameSite)
    } else if isInvalid {
        result.error = WTF.String(fromUTF8: "InvalidParameter")
        return result
    }

    if let value = protocolFilter.getValue(WTF.String(fromUTF8: "value")).get() {
        // https://w3c.github.io/webdriver-bidi/#deserialize-protocol-bytes
        guard let object = value.asObject().get() else {
            result.error = WTF.String(fromUTF8: "InvalidParameter")
            return result
        }

        let typeString = object.getString(WTF.String(fromUTF8: "type")).description
        let valueString = object.getString(WTF.String(fromUTF8: "value"))
        if valueString.isNull() {
            result.error = WTF.String(fromUTF8: "InvalidParameter")
            return result
        }

        let decodedBytes: [UInt8]
        switch typeString {
        case "string":
            decodedBytes = utf8BytesForString(valueString)
        case "base64":
            guard let bytes = forgivingBase64Decode(valueString) else {
                result.error = WTF.String(fromUTF8: "InvalidParameter;value is not valid base64")
                return result
            }
            decodedBytes = bytes
        default:
            result.error = WTF.String(fromUTF8: "InvalidParameter")
            return result
        }

        var byteVector = WebKit.BidiCookieFilter.ByteVector()
        for byte in decodedBytes {
            byteVector.append(consuming: byte)
        }
        result.filter.value = .init(byteVector)
    }

    return result
}

@_expose(Cxx)
@used
func bidiCookieFilterMatches(_ filter: consuming WebKit.BidiCookieFilter, _ cookie: consuming WebCore.Cookie) -> Bool {
    if let name = Optional(fromCxx: filter.name), name.description != cookie.name.description {
        return false
    }
    if let value = Optional(fromCxx: filter.value) {
        let cookieBytes = utf8BytesForString(cookie.value)
        if value.size() != cookieBytes.count {
            return false
        }
        for index in 0..<cookieBytes.count where value[index] != cookieBytes[index] {
            return false
        }
    }
    if let domain = Optional(fromCxx: filter.domain), domain.description != domainForCookie(cookie.domain).description {
        return false
    }
    if let path = Optional(fromCxx: filter.path), path.description != cookie.path.description {
        return false
    }
    if let size = Optional(fromCxx: filter.size), UInt64(size) != sizeForCookie(cookie) {
        return false
    }
    if let httpOnly = Optional(fromCxx: filter.httpOnly), httpOnly != cookie.httpOnly {
        return false
    }
    if let secure = Optional(fromCxx: filter.secure), secure != cookie.secure {
        return false
    }
    if let sameSite = Optional(fromCxx: filter.sameSite), sameSite != sameSiteForCookie(cookie) {
        return false
    }
    if let expiry = Optional(fromCxx: filter.expiry), expiryForCookie(cookie) != UInt64(expiry) {
        return false
    }
    return true
}

// MARK: Storage partitions

// WebKit keeps one cookie store per user context and does not partition it by origin, so a storageKey
// sourceOrigin is a WebKit choice rather than a separate store: the partition holds the cookies whose
// domain domain-matches the origin's host (https://httpwg.org/specs/rfc6265.html#domain-matching).
@_expose(Cxx)
@used
func bidiStoragePartitionContainsCookie(_ sourceOriginHost: consuming WTF.String, _ cookie: consuming WebCore.Cookie) -> Bool {
    if sourceOriginHost.isNull() {
        return true
    }

    let hostUnits = sourceOriginHost.utf16Units
    let cookieDomainUnits = domainForCookie(cookie.domain).utf16Units
    if equalIgnoringASCIICase(hostUnits, cookieDomainUnits) {
        return true
    }
    if !isDomainCookie(cookie.domain) {
        return false
    }
    return hostUnits.count > cookieDomainUnits.count
        && endsWithIgnoringASCIICase(hostUnits, suffix: cookieDomainUnits)
        && hostUnits[hostUnits.count - cookieDomainUnits.count - 1] == 0x2E
}

@_expose(Cxx)
@used
func bidiStorageResolvePartition(
    _ partitionSpec: WTF.JSONImpl.Object?,
    _ session: WebKit.WebAutomationSession?
) -> WebKit.BidiStorageAgentSupport.ResolvedPartition {
    var outPartition = WebKit.BidiStorageAgentSupport.ResolvedPartition()
    guard let session else {
        outPartition.error = WTF.String(fromUTF8: "InternalError")
        return outPartition
    }

    if let partitionSpec {
        let typeString = partitionSpec.getString(WTF.String(fromUTF8: "type")).description
        if typeString != "context" && typeString != "storageKey" {
            outPartition.error = WTF.String(fromUTF8: "InvalidParameter")
            return outPartition
        }

        if typeString == "context" {
            guard let contextValue = partitionSpec.getValue(WTF.String(fromUTF8: "context")).get() else {
                outPartition.error = WTF.String(fromUTF8: "InvalidParameter")
                return outPartition
            }
            var context = WTF.String()
            if !contextValue.asString(&context) || context.isNull() {
                outPartition.error = WTF.String(fromUTF8: "InvalidParameter")
                return outPartition
            }
            if context.isEmpty() {
                outPartition.error = WTF.String(fromUTF8: "FrameNotFound")
                return outPartition
            }

            if !WebKit.BidiStorageAgentSupport.resolvePartitionStore(session, true, context, &outPartition) {
                outPartition.error = WTF.String(fromUTF8: "FrameNotFound")
            }
            return outPartition
        }
    }

    var userContext = WTF.String(fromUTF8: "default")
    var sourceOrigin = WTF.String()
    if let partitionSpec {
        if let userContextValue = partitionSpec.getValue(WTF.String(fromUTF8: "userContext")).get() {
            if !userContextValue.asString(&userContext) || userContext.isNull() {
                outPartition.error = WTF.String(fromUTF8: "InvalidParameter")
                return outPartition
            }
        }
        if let sourceOriginValue = partitionSpec.getValue(WTF.String(fromUTF8: "sourceOrigin")).get() {
            if !sourceOriginValue.asString(&sourceOrigin) || sourceOrigin.isNull() {
                outPartition.error = WTF.String(fromUTF8: "InvalidParameter")
                return outPartition
            }
        }
    }

    if !session.isValidUserContext(userContext) {
        outPartition.error = WTF.String(fromUTF8: "NoSuchUserContext")
        return outPartition
    }
    if !WebKit.BidiStorageAgentSupport.resolvePartitionStore(session, false, userContext, &outPartition) {
        outPartition.error = WTF.String(fromUTF8: "NoSuchStoragePartition")
        return outPartition
    }

    if !sourceOrigin.isNull() {
        var host = WTF.String()
        var serializedOrigin = WTF.String()
        if !WebKit.BidiStorageAgentSupport.parseSourceOrigin(sourceOrigin, &host, &serializedOrigin) {
            outPartition.error = WTF.String(fromUTF8: "InvalidParameter;sourceOrigin is not a valid origin")
            return outPartition
        }
        outPartition.sourceOriginHost = host
        outPartition.sourceOrigin = serializedOrigin
    }

    outPartition.userContext = userContext
    return outPartition
}

// FIXME: setCookie is being reworked in https://bugs.webkit.org/show_bug.cgi?id=288111.
@_expose(Cxx)
@used
func bidiStorageParseSetCookie(_ cookie: WTF.JSONImpl.Object) -> WebKit.BidiStorageAgentSupport.SetCookieResult {
    var result = WebKit.BidiStorageAgentSupport.SetCookieResult()
    let name = cookie.getString(WTF.String(fromUTF8: "name"))
    let value = cookie.getString(WTF.String(fromUTF8: "value"))
    let domain = cookie.getString(WTF.String(fromUTF8: "domain"))

    if name.isEmpty() || value.isEmpty() || domain.isEmpty() {
        result.error = WTF.String(fromUTF8: "InternalError")
        return result
    }

    result.cookie.name = name
    result.cookie.value = value
    result.cookie.domain = domain
    result.cookie.path = cookie.getString(WTF.String(fromUTF8: "path"))
    result.cookie.secure = Optional(fromCxx: cookie.getBoolean(WTF.String(fromUTF8: "secure"))) ?? false
    result.cookie.httpOnly = Optional(fromCxx: cookie.getBoolean(WTF.String(fromUTF8: "httpOnly"))) ?? false
    return result
}

#endif
