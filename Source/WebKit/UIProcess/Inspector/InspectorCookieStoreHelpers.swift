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

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

@_expose(Cxx)
@used
func cookieFilterFromProtocol(_ filter: WTF.JSONImpl.Object?) -> WebKit.CookieFilter {
    var parsed = WebKit.CookieFilter()
    guard let filter else {
        return parsed
    }

    var remaining = filter.size()
    if remaining == 0 {
        return parsed
    }

    let name = filter.getString(WebKit.InspectorCookieFilterKeys.protocolKey(0))
    if !name.isNull() {
        parsed.name = name
        remaining -= 1
        if remaining == 0 {
            return parsed
        }
    }

    let httpOnly = filter.getBoolean(WebKit.InspectorCookieFilterKeys.protocolKey(1))
    if Optional(fromCxx: httpOnly) != nil {
        parsed.httpOnly = httpOnly
        remaining -= 1
        if remaining == 0 {
            return parsed
        }
    }

    let secure = filter.getBoolean(WebKit.InspectorCookieFilterKeys.protocolKey(2))
    if Optional(fromCxx: secure) != nil {
        parsed.secure = secure
        remaining -= 1
        if remaining == 0 {
            return parsed
        }
    }

    let domain = filter.getString(WebKit.InspectorCookieFilterKeys.protocolKey(3))
    if !domain.isNull() {
        parsed.domain = domain
        remaining -= 1
        if remaining == 0 {
            return parsed
        }
    }

    let path = filter.getString(WebKit.InspectorCookieFilterKeys.protocolKey(4))
    if !path.isNull() {
        parsed.path = path
        remaining -= 1
        if remaining == 0 {
            return parsed
        }
    }

    if let partitionKey = filter.getValue(WebKit.InspectorCookieFilterKeys.protocolKey(5)).get() {
        if partitionKey.type() == .String {
            var partitionKeyValue = WTF.String()
            if partitionKey.asString(&partitionKeyValue) {
                parsed.partitionKey = .init(partitionKeyValue)
            }
        }
        remaining -= 1
        if remaining == 0 {
            return parsed
        }
    }

    parsed.value = filter.getString(WebKit.InspectorCookieFilterKeys.protocolKey(6))
    return parsed
}

private func nonEmptyStringsEqual(_ lhs: borrowing WTF.String, _ rhs: borrowing WTF.String) -> Bool {
    let count = Int(lhs.length())
    guard count == Int(rhs.length()) else {
        return false
    }
    if lhs.is8Bit() {
        let lhsChars: Span<WTF.Latin1Character> = lhs.span8()
        if rhs.is8Bit() {
            let rhsChars: Span<WTF.Latin1Character> = rhs.span8()
            for i in 0..<count where lhsChars[i].value != rhsChars[i].value {
                return false
            }
            return true
        }
        let rhsChars: Span<UInt16> = rhs.checkedSpan16()
        for i in 0..<count where UInt16(lhsChars[i].value) != rhsChars[i] {
            return false
        }
        return true
    }
    let lhsChars: Span<UInt16> = lhs.checkedSpan16()
    if rhs.is8Bit() {
        let rhsChars: Span<WTF.Latin1Character> = rhs.span8()
        for i in 0..<count where lhsChars[i] != UInt16(rhsChars[i].value) {
            return false
        }
        return true
    }
    let rhsChars: Span<UInt16> = rhs.checkedSpan16()
    for i in 0..<count where lhsChars[i] != rhsChars[i] {
        return false
    }
    return true
}

// `filter` and `cookie` are borrowed read-only for synchronous leaf comparisons with no re-entrant callbacks.
@_expose(Cxx)
@used
func cookieFilterMatches(_ filter: borrowing WebKit.CookieFilter, _ cookie: borrowing WebCore.Cookie) -> Bool {
    if let httpOnly = Optional(fromCxx: filter.httpOnly), cookie.httpOnly != httpOnly {
        return false
    }

    if let secure = Optional(fromCxx: filter.secure), cookie.secure != secure {
        return false
    }

    if !filter.name.isEmpty(), !nonEmptyStringsEqual(cookie.name, filter.name) {
        return false
    }

    if !filter.value.isEmpty(), !nonEmptyStringsEqual(cookie.value, filter.value) {
        return false
    }

    if !filter.domain.isEmpty(), !nonEmptyStringsEqual(cookie.domain, filter.domain) {
        return false
    }

    if !filter.path.isEmpty(), !nonEmptyStringsEqual(cookie.path, filter.path) {
        return false
    }

    // Compare by emptiness first: an unpartitioned cookie's key may be a null String, which != "".
    if let partitionKey = Optional(fromCxx: filter.partitionKey) {
        if partitionKey.isEmpty() ? !cookie.partitionKey.isEmpty() : !nonEmptyStringsEqual(cookie.partitionKey, partitionKey) {
            return false
        }
    }

    return true
}
