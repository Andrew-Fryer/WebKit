// Copyright (C) 2017-2021 Apple Inc. All rights reserved.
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
import wtf

// The stores behind the WKDirectories members; those check their arguments.

@objc(WKStorage)
@implementation
extension _WKWebsiteDataStoreConfiguration {
    // swift-format-ignore: NoLeadingUnderscores
    @objc(_pathForDirectory:)
    func _path(for directory: _WKWebsiteDataStoreDirectory) -> String? {
        let path = _configurationForSwift()[stringSetting(directory)]
        return path.isNull() ? nil : path.description
    }

    // swift-format-ignore: NoLeadingUnderscores
    @objc(_setPath:forDirectory:)
    func _setPath(_ path: String?, for directory: _WKWebsiteDataStoreDirectory) {
        precondition(isPersistent && !_hasIdentifier)
        let configuration = _configurationForSwift()
        let value = path.map { WTF.String($0) } ?? WTF.String()
        switch directory {
        case .webStorage: configuration.setLocalStorageDirectory(consuming: value)
        case .indexedDBDatabase: configuration.setIndexedDBDatabaseDirectory(consuming: value)
        case .webSQLDatabase: configuration.setWebSQLDatabaseDirectory(consuming: value)
        case .cookieStorageFile: configuration.setCookieStorageFile(consuming: value)
        case .resourceLoadStatistics: configuration.setResourceLoadStatisticsDirectory(consuming: value)
        case .cacheStorage: configuration.setCacheStorageDirectory(consuming: value)
        case .serviceWorkerRegistration: configuration.setServiceWorkerRegistrationDirectory(consuming: value)
        case .networkCache: configuration.setNetworkCacheDirectory(consuming: value)
        case .deviceIdHashSaltsStorage: configuration.setDeviceIdHashSaltsStorageDirectory(consuming: value)
        case .mediaCache: configuration.setMediaCacheDirectory(consuming: value)
        case .mediaKeysStorage: configuration.setMediaKeysStorageDirectory(consuming: value)
        case .hstsStorage: configuration.setHSTSStorageDirectory(consuming: value)
        case .alternativeServices: configuration.setAlternativeServicesDirectory(consuming: value)
        case .generalStorage: configuration.setGeneralStorageDirectory(consuming: value)
        case .resourceMonitorThrottler: configuration.setResourceMonitorThrottlerDirectory(consuming: value)
        @unknown default: fatalError()
        }
    }

    // swift-format-ignore: NoLeadingUnderscores
    var _hasIdentifier: Bool {
        @objc(_hasIdentifier)
        get { Optional(fromCxx: _configurationForSwift().identifier()) != nil }
    }

    // swift-format-ignore: NoLeadingUnderscores
    var _storedOriginQuotaRatio: NSNumber? {
        get { Optional(fromCxx: _configurationForSwift().originQuotaRatio()).map { NSNumber(value: $0) } }
        @objc(_setStoredOriginQuotaRatio:)
        set { _configurationForSwift().setOriginQuotaRatio(newValue.map { .init($0.doubleValue) } ?? .init()) }
    }

    // swift-format-ignore: NoLeadingUnderscores
    var _storedTotalQuotaRatio: NSNumber? {
        get { Optional(fromCxx: _configurationForSwift().totalQuotaRatio()).map { NSNumber(value: $0) } }
        @objc(_setStoredTotalQuotaRatio:)
        set { _configurationForSwift().setTotalQuotaRatio(newValue.map { .init($0.doubleValue) } ?? .init()) }
    }

    // swift-format-ignore: NoLeadingUnderscores
    var _webContentRestrictionsConfigurationPath: String? {
        get { _configurationForSwift()[.WebContentRestrictionsConfigurationFile].description }
        @objc(_setWebContentRestrictionsConfigurationPath:)
        set {
            let value = newValue.map { WTF.String($0) } ?? WTF.String()
            _configurationForSwift().setWebContentRestrictionsConfigurationFile(consuming: value)
        }
    }
}

private func stringSetting(_ directory: _WKWebsiteDataStoreDirectory) -> WebKit.WebsiteDataStoreConfiguration.StringSetting {
    switch directory {
    case .webStorage: .LocalStorageDirectory
    case .indexedDBDatabase: .IndexedDBDatabaseDirectory
    case .webSQLDatabase: .WebSQLDatabaseDirectory
    case .cookieStorageFile: .CookieStorageFile
    case .resourceLoadStatistics: .ResourceLoadStatisticsDirectory
    case .cacheStorage: .CacheStorageDirectory
    case .serviceWorkerRegistration: .ServiceWorkerRegistrationDirectory
    case .networkCache: .NetworkCacheDirectory
    case .deviceIdHashSaltsStorage: .DeviceIdHashSaltsStorageDirectory
    case .mediaCache: .MediaCacheDirectory
    case .mediaKeysStorage: .MediaKeysStorageDirectory
    case .hstsStorage: .HSTSStorageDirectory
    case .alternativeServices: .AlternativeServicesDirectory
    case .generalStorage: .GeneralStorageDirectory
    case .resourceMonitorThrottler: .ResourceMonitorThrottlerDirectory
    @unknown default: fatalError()
    }
}
