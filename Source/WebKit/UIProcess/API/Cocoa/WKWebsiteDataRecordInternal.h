/*
 * Copyright (C) 2015-2018 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#import "WKWebsiteDataRecordPrivate.h"

#import "APIWebsiteDataRecord.h"
#import "WKObject.h"
#import <wtf/AlignedStorage.h>
#import <wtf/OptionSet.h>

namespace WebKit {

template<> struct WrapperTraits<API::WebsiteDataRecord> {
    using WrapperClass = WKWebsiteDataRecord;
};

static inline std::optional<WebsiteDataType> toWebsiteDataType(NSString *websiteDataType)
{
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeCookies])
        return WebsiteDataType::Cookies;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeFetchCache])
        return WebsiteDataType::DOMCache;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeDiskCache])
        return WebsiteDataType::DiskCache;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeMemoryCache])
        return WebsiteDataType::MemoryCache;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeSessionStorage])
        return WebsiteDataType::SessionStorage;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeLocalStorage])
        return WebsiteDataType::LocalStorage;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeWebSQLDatabases])
        return WebsiteDataType::WebSQLDatabases;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeIndexedDBDatabases])
        return WebsiteDataType::IndexedDBDatabases;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeServiceWorkerRegistrations])
        return WebsiteDataType::ServiceWorkerRegistrations;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeFileSystem])
        return WebsiteDataType::FileSystem;
    if ([websiteDataType isEqualToString:_WKWebsiteDataTypeHSTSCache])
        return WebsiteDataType::HSTSCache;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeMediaKeys])
        return WebsiteDataType::MediaKeys;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeHashSalt])
        return WebsiteDataType::DeviceIdHashSalt;
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeSearchFieldRecentSearches])
        return WebsiteDataType::SearchFieldRecentSearches;
    if ([websiteDataType isEqualToString:_WKWebsiteDataTypeResourceLoadStatistics])
        return WebsiteDataType::ResourceLoadStatistics;
    if ([websiteDataType isEqualToString:_WKWebsiteDataTypeCredentials])
        return WebsiteDataType::Credentials;
    if ([websiteDataType isEqualToString:_WKWebsiteDataTypeAdClickAttributions])
        return WebsiteDataType::PrivateClickMeasurements;
    if ([websiteDataType isEqualToString:_WKWebsiteDataTypePrivateClickMeasurements])
        return WebsiteDataType::PrivateClickMeasurements;
#if HAVE(ALTERNATIVE_SERVICE)
    if ([websiteDataType isEqualToString:_WKWebsiteDataTypeAlternativeServices])
        return WebsiteDataType::AlternativeServices;
#endif
#if ENABLE(SCREEN_TIME)
    if ([websiteDataType isEqualToString:WKWebsiteDataTypeScreenTime])
        return WebsiteDataType::ScreenTime;
#endif
    if ([websiteDataType isEqualToString:_WKWebsiteDataTypeEnhancedSecurityRecord])
        return WebsiteDataType::EnhancedSecurityRecord;

    if ([websiteDataType isEqualToString:_WKWebsiteDataTypeIsolatedSiteRecord])
        return WebsiteDataType::IsolatedSiteRecord;
    return std::nullopt;
}

// FIXME: Remove these three readers when a HashMap and a HashSet of a record import as safe types.
inline std::optional<uint64_t> websiteDataRecordTotalSize(const API::WebsiteDataRecord& record)
{
    if (auto& size = record.websiteDataRecord().size)
        return size->totalSize;
    return std::nullopt;
}

inline Vector<std::pair<unsigned, uint64_t>> websiteDataRecordTypeSizes(const API::WebsiteDataRecord& record)
{
    auto& size = record.websiteDataRecord().size;
    if (!size)
        return { };
    return WTF::map(size->typeSizes, [](auto& entry) {
        return std::pair<unsigned, uint64_t> { entry.key, entry.value };
    });
}

inline Vector<String> websiteDataRecordOriginStrings(const API::WebsiteDataRecord& record)
{
    return WTF::map(record.websiteDataRecord().origins, [](auto& origin) {
        return origin.toString();
    });
}

static inline OptionSet<WebKit::WebsiteDataType> toWebsiteDataTypes(NSSet *websiteDataTypes)
{
    OptionSet<WebKit::WebsiteDataType> result;

    for (NSString *websiteDataType in websiteDataTypes) {
        if (auto dataType = toWebsiteDataType(websiteDataType))
            result.add(*dataType);
    }

    return result;
}

}

// Declared so a Swift `@objc(WKDescription) @implementation` can override NSObject's `description`.
@interface WKWebsiteDataRecord (WKDescription)
- (nonnull NSString *)description;
@end

@interface WKWebsiteDataRecord () <WKObject> {
@package
    AlignedStorage<API::WebsiteDataRecord> _websiteDataRecord;
}
- (nonnull API::WebsiteDataRecord *)_websiteDataRecordForSwift NS_RETURNS_INNER_POINTER NS_SWIFT_NONISOLATED;
@end
