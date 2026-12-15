// Copyright (C) 2015-2016 Apple Inc. All rights reserved.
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

import Foundation

import WebKit_Internal
import WebKit_Private.WKWebsiteDataRecordPrivate
import wtf

// The WKProperties category of WKWebsiteDataRecord (declared beside the main @interface in WKWebsiteDataRecord.h).
//
// Both members are nonisolated: the record is immutable once it is handed out, so an app may read it from any thread.

@objc(WKProperties)
@implementation
extension WKWebsiteDataRecord {
    nonisolated var displayName: String {
        _websiteDataRecordForSwift().displayName().description
    }

    nonisolated var dataTypes: Set<String> {
        let types = _websiteDataRecordForSwift().types()
        return Set(dataTypeNames.filter { types.contains($0.0) }.map(\.1))
    }
}

// The public and private WKWebsiteDataType strings of the WebsiteDataTypes a record holds.
// The #if arms follow the WebsiteDataType enum's.
private let dataTypeNames: [(WebKit.WebsiteDataType, String)] = {
    var names: [(WebKit.WebsiteDataType, String)] = [
        (.Cookies, WKWebsiteDataTypeCookies),
        (.DiskCache, WKWebsiteDataTypeDiskCache),
        (.DOMCache, WKWebsiteDataTypeFetchCache),
        (.MemoryCache, WKWebsiteDataTypeMemoryCache),
        (.SessionStorage, WKWebsiteDataTypeSessionStorage),
        (.LocalStorage, WKWebsiteDataTypeLocalStorage),
        (.WebSQLDatabases, WKWebsiteDataTypeWebSQLDatabases),
        (.IndexedDBDatabases, WKWebsiteDataTypeIndexedDBDatabases),
        (.ServiceWorkerRegistrations, WKWebsiteDataTypeServiceWorkerRegistrations),
        (.FileSystem, WKWebsiteDataTypeFileSystem),
        (.HSTSCache, _WKWebsiteDataTypeHSTSCache),
        (.MediaKeys, WKWebsiteDataTypeMediaKeys),
        (.SearchFieldRecentSearches, WKWebsiteDataTypeSearchFieldRecentSearches),
        (.DeviceIdHashSalt, WKWebsiteDataTypeHashSalt),
        (.ResourceLoadStatistics, _WKWebsiteDataTypeResourceLoadStatistics),
        (.Credentials, _WKWebsiteDataTypeCredentials),
        (.PrivateClickMeasurements, _WKWebsiteDataTypePrivateClickMeasurements),
        (.EnhancedSecurityRecord, _WKWebsiteDataTypeEnhancedSecurityRecord),
        (.IsolatedSiteRecord, _WKWebsiteDataTypeIsolatedSiteRecord),
    ]
    #if HAVE_ALTERNATIVE_SERVICE
    names.append((.AlternativeServices, _WKWebsiteDataTypeAlternativeServices))
    #endif
    #if ENABLE_SCREEN_TIME
    names.append((.ScreenTime, WKWebsiteDataTypeScreenTime))
    #endif
    return names
}()

// The description category of WKWebsiteDataRecord (declared in WKWebsiteDataRecordInternal.h).
@objc(WKDescription)
@implementation
extension WKWebsiteDataRecord {
    nonisolated func description() -> String {
        let address = String(UInt(bitPattern: ObjectIdentifier(self)), radix: 16)
        var result = "<\(NSStringFromClass(WKWebsiteDataRecord.self)): 0x\(address); displayName = \(displayName); "
        result += "dataTypes = { \(dataTypesDescription(dataTypes)) }"
        if let dataSize = _dataSize {
            result += "; _dataSize = { \(dataSize.totalSize) bytes }"
        }
        return result + ">"
    }
}

// The names `description` prints for the data types a record holds, in the order it prints them; a name is printed when the record
// holds any of its strings. The #if arms follow the WebsiteDataType enum's.
private let dataTypeLabels: [([String], String)] = {
    var labels: [([String], String)] = [
        ([WKWebsiteDataTypeDiskCache], "Disk Cache"),
        ([WKWebsiteDataTypeFetchCache], "Fetch Cache"),
        ([WKWebsiteDataTypeMemoryCache], "Memory Cache"),
        ([WKWebsiteDataTypeCookies], "Cookies"),
        ([WKWebsiteDataTypeSessionStorage], "Session Storage"),
        ([WKWebsiteDataTypeLocalStorage], "Local Storage"),
        ([WKWebsiteDataTypeWebSQLDatabases], "Web SQL"),
        ([WKWebsiteDataTypeIndexedDBDatabases], "IndexedDB"),
        ([WKWebsiteDataTypeServiceWorkerRegistrations], "Service Worker Registrations"),
        ([_WKWebsiteDataTypeHSTSCache], "HSTS Cache"),
        ([WKWebsiteDataTypeMediaKeys], "Media Keys"),
        ([WKWebsiteDataTypeHashSalt], "Hash Salt"),
        ([WKWebsiteDataTypeSearchFieldRecentSearches], "Search Field Recent Searches"),
        ([WKWebsiteDataTypeFileSystem], "File System"),
        ([_WKWebsiteDataTypeResourceLoadStatistics], "Resource Load Statistics"),
        ([_WKWebsiteDataTypeCredentials], "Credentials"),
        ([_WKWebsiteDataTypeAdClickAttributions, _WKWebsiteDataTypePrivateClickMeasurements], "Private Click Measurements"),
        ([_WKWebsiteDataTypeAlternativeServices], "Alternative Services"),
    ]
    #if ENABLE_SCREEN_TIME
    labels.append(([WKWebsiteDataTypeScreenTime], "Screen Time"))
    #endif
    labels.append(([_WKWebsiteDataTypeEnhancedSecurityRecord], "Enhanced Security Record"))
    labels.append(([_WKWebsiteDataTypeIsolatedSiteRecord], "Isolated Site Record"))
    return labels
}()

private func dataTypesDescription(_ dataTypes: Set<String>) -> String {
    dataTypeLabels.filter { $0.0.contains(where: dataTypes.contains) }.map(\.1).joined(separator: ", ")
}

// The WKPrivate category of WKWebsiteDataRecord (declared in WKWebsiteDataRecordPrivate.h). Both members are `nonisolated` for the
// reason the properties above are.
@objc(WKPrivate)
@implementation
extension WKWebsiteDataRecord {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _dataSize: _WKWebsiteDataSize? {
        let record = _websiteDataRecordForSwift()
        guard let totalSize = Optional(fromCxx: WebKit.websiteDataRecordTotalSize(record)) else {
            return nil
        }
        let sizes = WebKit.websiteDataRecordTypeSizes(record)
        var pairs: [[NSNumber]] = []
        for index in 0..<Int(sizes.size()) {
            pairs.append([NSNumber(value: sizes[index].first), NSNumber(value: sizes[index].second)])
        }
        return _WKWebsiteDataSize(totalSize: totalSize, typeSizes: pairs)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _originsStrings() -> [String] {
        let origins = WebKit.websiteDataRecordOriginStrings(_websiteDataRecordForSwift())
        var strings: [String] = []
        for index in 0..<Int(origins.size()) {
            strings.append(stringKeepingUnpairedSurrogates(origins[index]))
        }
        return strings
    }
}

// The WebsiteDataType a WKWebsiteDataType string names, compared by UTF-16 units; the table is dataTypeNames read the
// other way, with the legacy ad click attributions string naming private click measurements.
nonisolated func websiteDataType(forName name: String) -> WebKit.WebsiteDataType? {
    if _WKWebsiteDataTypeAdClickAttributions.utf16.elementsEqual(name.utf16) {
        return .PrivateClickMeasurements
    }
    return dataTypeNames.first { $0.1.utf16.elementsEqual(name.utf16) }?.0
}

// A String made from the UTF-16 units of a WTF::String, as an identifier or an origin may hold an unpaired surrogate that
// String's UTF-8 form would replace. It stays bridged to the NSString, which the Objective-C callers receive as it was.
func stringKeepingUnpairedSurrogates(_ string: WTF.String) -> String {
    let bytes = string.utf16Units.flatMap { [UInt8($0 & 0xFF), UInt8($0 >> 8)] }
    let nsString = NSString(data: Data(bytes), encoding: String.Encoding.utf16LittleEndian.rawValue)
    return (nsString ?? "") as String
}
