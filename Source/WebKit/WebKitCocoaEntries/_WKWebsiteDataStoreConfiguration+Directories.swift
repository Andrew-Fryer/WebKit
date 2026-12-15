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

// Built without C++ interoperability so that the exceptions raised here reach the caller's @catch.
// FIXME: Swift with C++ interoperability traps instead of passing an Objective-C exception on.

internal import Foundation
internal import WebKitCocoaEntriesHeaders

private func raise(_ name: NSExceptionName, _ reason: String) -> Never {
    NSException(name: name, reason: reason, userInfo: nil).raise()
    fatalError("NSException.raise returned")
}

private func checkFileURL(_ url: URL?) {
    if let url, !url.isFileURL {
        raise(.invalidArgumentException, "\(url as NSURL) is not a file URL")
    }
}

@objc(WKDirectories)
@implementation
extension _WKWebsiteDataStoreConfiguration {
    @objc(initWithIdentifier:)
    convenience init(identifier: UUID!) {
        guard let identifier else {
            raise(.invalidArgumentException, "Identifier is nil")
        }
        let uuidString = identifier.uuidString
        if uuidString == "00000000-0000-0000-0000-000000000000" || uuidString == "00000000-0000-0000-0000-000000000001" {
            raise(.invalidArgumentException, "Identifier (\(identifier.uuidString)) is invalid for data store")
        }
        self.init(validatedIdentifier: identifier)
    }

    @objc(initWithDirectory:)
    convenience init(directory: URL!) {
        guard let directory else {
            raise(.invalidArgumentException, "Directory is nil")
        }
        self.init(validatedDirectory: (directory as NSURL).path ?? "")
    }

    // nil for a null or empty path.
    private final func directoryURL(_ directory: _WKWebsiteDataStoreDirectory, isDirectory: Bool = true) -> URL? {
        guard let path = _path(for: directory), !path.isEmpty else {
            return nil
        }
        return NSURL.fileURL(withPath: path, isDirectory: isDirectory)
    }

    private final func setDirectory(_ url: URL?, _ directory: _WKWebsiteDataStoreDirectory, name: String) {
        if !isPersistent {
            raise(.invalidArgumentException, "Cannot set \(name) on a non-persistent _WKWebsiteDataStoreConfiguration.")
        }
        if _hasIdentifier {
            raise(.genericException, "Cannot set \(name) on a _WKWebsiteDataStoreConfiguration created with identifier")
        }
        checkFileURL(url)
        _setPath((url as NSURL?)?.path, for: directory)
    }

    // Declared nonnull, but callers pass nil to reset the path.
    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _webStorageDirectory: URL! {
        get { directoryURL(.webStorage) }
        @objc(_setWebStorageDirectory:)
        set { setDirectory(newValue, .webStorage, name: "_webStorageDirectory") }
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _indexedDBDatabaseDirectory: URL! {
        get { directoryURL(.indexedDBDatabase) }
        @objc(_setIndexedDBDatabaseDirectory:)
        set { setDirectory(newValue, .indexedDBDatabase, name: "_indexedDBDatabaseDirectory") }
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _webSQLDatabaseDirectory: URL! {
        get { directoryURL(.webSQLDatabase) }
        @objc(_setWebSQLDatabaseDirectory:)
        set { setDirectory(newValue, .webSQLDatabase, name: "_webSQLDatabaseDirectory") }
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _cookieStorageFile: URL! {
        get { directoryURL(.cookieStorageFile, isDirectory: false) }
        @objc(_setCookieStorageFile:)
        set {
            if !isPersistent {
                raise(.invalidArgumentException, "Cannot set _cookieStorageFile on a non-persistent _WKWebsiteDataStoreConfiguration.")
            }
            if _hasIdentifier {
                raise(.genericException, "Cannot set _cookieStorageFile on a _WKWebsiteDataStoreConfiguration created with identifier")
            }
            checkFileURL(newValue)
            if (newValue as NSURL?)?.hasDirectoryPath == true {
                raise(.invalidArgumentException, "The cookie storage path must point to a file, not a directory.")
            }
            _setPath((newValue as NSURL?)?.path, for: .cookieStorageFile)
        }
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _resourceLoadStatisticsDirectory: URL! {
        get { directoryURL(.resourceLoadStatistics) }
        @objc(_setResourceLoadStatisticsDirectory:)
        set { setDirectory(newValue, .resourceLoadStatistics, name: "_resourceLoadStatisticsDirectory") }
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _cacheStorageDirectory: URL! {
        get { directoryURL(.cacheStorage) }
        @objc(_setCacheStorageDirectory:)
        set { setDirectory(newValue, .cacheStorage, name: "_cacheStorageDirectory") }
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _serviceWorkerRegistrationDirectory: URL! {
        get { directoryURL(.serviceWorkerRegistration) }
        @objc(_setServiceWorkerRegistrationDirectory:)
        set { setDirectory(newValue, .serviceWorkerRegistration, name: "_serviceWorkerRegistrationDirectory") }
    }

    var networkCacheDirectory: URL? {
        get { directoryURL(.networkCache) }
        set { setDirectory(newValue, .networkCache, name: "networkCacheDirectory") }
    }

    var deviceIdHashSaltsStorageDirectory: URL? {
        get { directoryURL(.deviceIdHashSaltsStorage) }
        set { setDirectory(newValue, .deviceIdHashSaltsStorage, name: "deviceIdHashSaltsStorageDirectory") }
    }

    var mediaCacheDirectory: URL? {
        get { directoryURL(.mediaCache) }
        set { setDirectory(newValue, .mediaCache, name: "mediaCacheDirectory") }
    }

    var mediaKeysStorageDirectory: URL? {
        get { directoryURL(.mediaKeysStorage) }
        set { setDirectory(newValue, .mediaKeysStorage, name: "mediaKeysStorageDirectory") }
    }

    var hstsStorageDirectory: URL? {
        get { directoryURL(.hstsStorage) }
        @objc(setHSTSStorageDirectory:)
        set { setDirectory(newValue, .hstsStorage, name: "hstsStorageDirectory") }
    }

    var alternativeServicesStorageDirectory: URL? {
        get { directoryURL(.alternativeServices) }
        set {
            // This message names the property alternativeServicesDirectory.
            if !isPersistent {
                raise(
                    .invalidArgumentException,
                    "Cannot set alternativeServicesDirectory on a non-persistent _WKWebsiteDataStoreConfiguration."
                )
            }
            setDirectory(newValue, .alternativeServices, name: "alternativeServicesStorageDirectory")
        }
    }

    var generalStorageDirectory: URL? {
        get { directoryURL(.generalStorage) }
        set { setDirectory(newValue, .generalStorage, name: "generalStorageDirectory") }
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    var _resourceMonitorThrottlerDirectory: URL! {
        get { directoryURL(.resourceMonitorThrottler) }
        @objc(_setResourceMonitorThrottlerDirectory:)
        set { setDirectory(newValue, .resourceMonitorThrottler, name: "_resourceMonitorThrottlerDirectory") }
    }

    var webContentRestrictionsConfigurationURL: URL? {
        get {
            guard let path = _webContentRestrictionsConfigurationPath, !path.isEmpty else {
                return nil
            }
            return NSURL.fileURL(withPath: path)
        }
        set {
            checkFileURL(newValue)
            _webContentRestrictionsConfigurationPath = (newValue as NSURL?)?.path
        }
    }

    var originQuotaRatio: NSNumber? {
        get { _storedOriginQuotaRatio }
        set {
            if let ratio = newValue?.doubleValue, ratio < 0.0 || ratio > 1.0 {
                raise(.invalidArgumentException, "OriginQuotaRatio must be in the range [0.0, 1]")
            }
            _storedOriginQuotaRatio = newValue
        }
    }

    var totalQuotaRatio: NSNumber? {
        get { _storedTotalQuotaRatio }
        set {
            if let ratio = newValue?.doubleValue, ratio < 0.0 || ratio > 1.0 {
                raise(.invalidArgumentException, "TotalQuotaRatio must be in the range [0.0, 1]")
            }
            _storedTotalQuotaRatio = newValue
        }
    }
}
