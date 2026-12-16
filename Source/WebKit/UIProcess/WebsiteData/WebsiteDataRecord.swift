// Copyright (C) 2015 Apple Inc. All rights reserved.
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

internal import WebCore
import WebKit_Internal
#if WTF_PLATFORM_COCOA
import pal.spi.cf.CFNetworkSPI
#endif
import wtf

// Compares the code units as the C++ did: ASCII case folded, so a Unicode-aware comparison of the Swift strings would differ.
private func asciiLowercased(_ unit: UInt16) -> UInt16 {
    (0x41...0x5A).contains(unit) ? unit + 0x20 : unit
}

extension WebKit {
    @cxx
    @implementation
    static func websiteDataRecordHostIsInDomain(_ host: WTF.String, _ domain: WTF.String) -> Bool {
        let hostUnits = host.utf16Units
        let domainUnits = domain.utf16Units
        guard hostUnits.count >= domainUnits.count else {
            return false
        }
        let suffixStart = hostUnits.count - domainUnits.count
        guard zip(hostUnits[suffixStart...], domainUnits).allSatisfy({ asciiLowercased($0) == asciiLowercased($1) }) else {
            return false
        }
        return suffixStart == 0 || hostUnits[suffixStart - 1] == 0x2E
    }

    @cxx
    @implementation
    static func displayNameForCookieHostName(_ hostName: WTF.String) -> WTF.String {
        #if WTF_PLATFORM_COCOA
        if hostName.utf16Units.elementsEqual((kCFHTTPCookieLocalFileDomain as Swift.String).utf16) {
            return WebKit.displayNameForLocalFiles()
        }
        #endif
        return WebKit.displayNameForHostName(hostName)
    }

    @cxx
    @implementation
    static func displayNameForHostName(_ hostName: WTF.String) -> WTF.String {
        WebKit.topPrivatelyControlledDomain(hostName)
    }

    @cxx
    @implementation
    static func displayNameForOrigin(_ securityOrigin: WebCore.SecurityOriginData) -> WTF.String {
        let origin = securityOrigin
        let scheme = origin[.Protocol].description
        if scheme == "file" {
            return WebKit.displayNameForLocalFiles()
        }
        if scheme == "http" || scheme == "https" {
            return WebKit.displayNameForHostName(origin[.Host])
        }
        return WTF.String()
    }

    // The collector's name for an entry: the display name, else (when any origin is allowed) the protocol and the host, as the
    // C++ made it; null when it has none and none is allowed, which skips the entry.
    @cxx
    @implementation
    static func displayNameOrFallback(_ securityOrigin: WebCore.SecurityOriginData, _ allowsAnyOrigin: Bool) -> WTF.String {
        let name = WebKit.displayNameForOrigin(securityOrigin)
        if !name.isNull() || !allowsAnyOrigin {
            return name
        }
        // Built from UTF-16 units so an unpaired surrogate survives.
        let scheme = securityOrigin[.Protocol].utf16Units
        let host = securityOrigin[.Host].utf16Units
        return WTF.String(utf16Units: host.isEmpty ? scheme : scheme + [0x20] + host)
    }
}
