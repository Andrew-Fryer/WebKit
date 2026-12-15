// Copyright (C) 2014-2019 Apple Inc. All rights reserved.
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
import WebKit_Private.WKWebsiteDataStorePrivate
import wtf

// The WKDataManagement category of WKWebsiteDataStore (declared beside the main @interface in WKWebsiteDataStore.h).
//
// Every member is nonisolated, so an app may call these from any thread. The completion blocks keep their header type and are
// only passed on as values.
//
// FIXME: removeData, fetchData, restoreData and proxyConfigurations stay in the Objective-C @implementation until the store has a
// removeData and fetchData that take no WTF::Function. removeDataStore(forIdentifier:) stays because its public block takes Error?
// and its private one Error, so passing the block on does not typecheck.

@objc(WKDataManagement)
@implementation
extension WKWebsiteDataStore {
    @objc(persistent)
    nonisolated var isPersistent: Bool {
        @objc(isPersistent)
        get { _websiteDataStoreForSwift().isPersistent() }
    }

    @objc(defaultDataStore)
    nonisolated class func `default`() -> WKWebsiteDataStore {
        wrapperOf(WebKit.WebsiteDataStore.defaultDataStore())
    }

    @objc(nonPersistentDataStore)
    nonisolated class func nonPersistent() -> WKWebsiteDataStore {
        // The `Ref` holds the only reference until the wrapper is retained.
        let store = WebKit.WebsiteDataStore.createNonPersistent()
        return withExtendedLifetime(store) { wrapperOf(store.ptr()) }
    }

    nonisolated class func allWebsiteDataTypes() -> Set<String> {
        // The Objective-C kept one set, built on first use.
        allTypes
    }

    // `nil` for the default and non-persistent stores, as the Objective-C answered.
    nonisolated var identifier: UUID? {
        guard let identifier = Optional(fromCxx: _websiteDataStoreForSwift().configurationForSwift().ptr().identifier()) else {
            return nil
        }
        return UUID(uuidString: identifier.toString().description)
    }

    nonisolated var httpCookieStore: WKHTTPCookieStore {
        cookieStoreWrapper()
    }

    // FIXME: (rdar://193769594) The store's cookieStore() is a LIFETIME_BOUND accessor of a shared reference that returns a shared
    // reference, which makes every Swift call unsafe.
    // Safe because self owns the store, which owns the cookie store, for the whole call; only the wrapper, which Swift retains, escapes.
    @nonobjc
    private nonisolated func cookieStoreWrapper() -> WKHTTPCookieStore {
        guard let cookieStore = unsafe _websiteDataStoreForSwift().cookieStore().wrapper() as? WKHTTPCookieStore else {
            preconditionFailure("The cookie store's wrapper is not a WKHTTPCookieStore")
        }
        return cookieStore
    }

    nonisolated func fetchDataRecords(
        ofTypes dataTypes: Set<String>,
        completionHandler: @escaping @MainActor @Sendable ([WKWebsiteDataRecord]) -> Void
    ) {
        _fetchDataRecords(ofTypes: dataTypes, with: [], completionHandler: completionHandler)
    }

    nonisolated class func fetchAllDataStoreIdentifiers(_ completionHandler: @escaping @MainActor @Sendable ([UUID]) -> Void) {
        _fetchAllIdentifiers(completionHandler)
    }
}

// A wrapper of another class is a bug that stops the process, as checked_objc_cast does.
private func wrapperOf(_ store: WebKit.WebsiteDataStore) -> WKWebsiteDataStore {
    guard let wrapper = store.wrapper() as? WKWebsiteDataStore else {
        preconditionFailure("The website data store's wrapper is not a WKWebsiteDataStore")
    }
    return wrapper
}

private let allTypes: Set<String> = {
    var types: Set<String> = [
        WKWebsiteDataTypeDiskCache,
        WKWebsiteDataTypeFetchCache,
        WKWebsiteDataTypeMemoryCache,
        WKWebsiteDataTypeCookies,
        WKWebsiteDataTypeSessionStorage,
        WKWebsiteDataTypeLocalStorage,
        WKWebsiteDataTypeIndexedDBDatabases,
        WKWebsiteDataTypeServiceWorkerRegistrations,
        WKWebsiteDataTypeWebSQLDatabases,
        WKWebsiteDataTypeFileSystem,
        WKWebsiteDataTypeSearchFieldRecentSearches,
        WKWebsiteDataTypeMediaKeys,
        WKWebsiteDataTypeHashSalt,
    ]
    #if ENABLE_SCREEN_TIME
    types.insert(WKWebsiteDataTypeScreenTime)
    #endif
    return types
}()

extension WKWebsiteDataStore {
    nonisolated static var allTypesIncludingPrivate: Set<String> {
        allTypes.union([
            _WKWebsiteDataTypeHSTSCache,
            _WKWebsiteDataTypeResourceLoadStatistics,
            _WKWebsiteDataTypeCredentials,
            _WKWebsiteDataTypeAdClickAttributions,
            _WKWebsiteDataTypePrivateClickMeasurements,
            _WKWebsiteDataTypeAlternativeServices,
            _WKWebsiteDataTypeEnhancedSecurityRecord,
            _WKWebsiteDataTypeIsolatedSiteRecord,
        ])
    }
}
