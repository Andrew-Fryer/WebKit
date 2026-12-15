/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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

#import "_WKWebsiteDataStoreConfiguration.h"

NS_HEADER_AUDIT_BEGIN(nullability, sendability)

// FIXME: Swift with C++ interoperability traps instead of passing an Objective-C exception on.

typedef NS_ENUM(NSInteger, _WKWebsiteDataStoreDirectory) {
    _WKWebsiteDataStoreDirectoryWebStorage,
    _WKWebsiteDataStoreDirectoryIndexedDBDatabase,
    _WKWebsiteDataStoreDirectoryWebSQLDatabase,
    _WKWebsiteDataStoreDirectoryCookieStorageFile,
    _WKWebsiteDataStoreDirectoryResourceLoadStatistics,
    _WKWebsiteDataStoreDirectoryCacheStorage,
    _WKWebsiteDataStoreDirectoryServiceWorkerRegistration,
    _WKWebsiteDataStoreDirectoryNetworkCache,
    _WKWebsiteDataStoreDirectoryDeviceIdHashSaltsStorage,
    _WKWebsiteDataStoreDirectoryMediaCache,
    _WKWebsiteDataStoreDirectoryMediaKeysStorage,
    _WKWebsiteDataStoreDirectoryHSTSStorage,
    _WKWebsiteDataStoreDirectoryAlternativeServices,
    _WKWebsiteDataStoreDirectoryGeneralStorage,
    _WKWebsiteDataStoreDirectoryResourceMonitorThrottler,
};

@interface _WKWebsiteDataStoreConfiguration (WKStorage)

// nil when the configuration's path is the null string.
- (nullable NSString *)_pathForDirectory:(_WKWebsiteDataStoreDirectory)directory NS_SWIFT_NAME(_path(for:));
- (void)_setPath:(nullable NSString *)path forDirectory:(_WKWebsiteDataStoreDirectory)directory NS_SWIFT_NAME(_setPath(_:for:));

@property (nonatomic, readonly, getter=_hasIdentifier) BOOL _hasIdentifier;
@property (nonatomic, nullable, copy, setter=_setStoredOriginQuotaRatio:) NSNumber *_storedOriginQuotaRatio;
@property (nonatomic, nullable, copy, setter=_setStoredTotalQuotaRatio:) NSNumber *_storedTotalQuotaRatio;
@property (nonatomic, nullable, copy, setter=_setWebContentRestrictionsConfigurationPath:) NSString *_webContentRestrictionsConfigurationPath;

@end

// Implemented by the Objective-C @implementation, which owns the configuration's construction.
@interface _WKWebsiteDataStoreConfiguration (WKStorageConstruction)

// These trust their argument: the WKDirectories members check it first.
- (instancetype)initWithValidatedIdentifier:(NSUUID *)identifier;
- (instancetype)initWithValidatedDirectory:(NSString *)path;

@end

NS_HEADER_AUDIT_END(nullability, sendability)
