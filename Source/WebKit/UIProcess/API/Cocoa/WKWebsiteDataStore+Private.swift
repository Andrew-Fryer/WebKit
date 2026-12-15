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

// The WKPrivate category of WKWebsiteDataStore (declared beside the other private members in WKWebsiteDataStorePrivate.h), the
// members that read or write one setting of the C++ store and take no completion handler.
//
// Every member is nonisolated, so an app may call these from any thread.
//
// The three deprecated settings below answer the constants the Objective-C answered: the setters do nothing.

@objc(WKPrivate)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _resourceLoadStatisticsEnabled: Bool {
        @objc(_resourceLoadStatisticsEnabled)
        get { _websiteDataStoreForSwift().trackingPreventionEnabled() }
        @objc(_setResourceLoadStatisticsEnabled:)
        set { _websiteDataStoreForSwift().setTrackingPreventionEnabled(newValue) }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _resourceLoadStatisticsDebugMode: Bool {
        @objc(_resourceLoadStatisticsDebugMode)
        get { _websiteDataStoreForSwift().resourceLoadStatisticsDebugMode() }
        @objc(_setResourceLoadStatisticsDebugMode:)
        set { _websiteDataStoreForSwift().setResourceLoadStatisticsDebugMode(newValue) }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _storageSiteValidationEnabled: Bool {
        @objc(_storageSiteValidationEnabled)
        get { _websiteDataStoreForSwift().storageSiteValidationEnabled() }
        @objc(_setStorageSiteValidationEnabled:)
        set { _websiteDataStoreForSwift().setStorageSiteValidationEnabled(newValue) }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setPrivateClickMeasurementDebugModeEnabled(_ enabled: Bool) {
        _websiteDataStoreForSwift().setPrivateClickMeasurementDebugMode(enabled)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _defaultDataStoreExists() -> Bool {
        WebKit.WebsiteDataStore.defaultDataStoreExists()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _deleteDefaultDataStoreForTesting() {
        WebKit.WebsiteDataStore.deleteDefaultDataStoreForTesting()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _allowWebsiteDataRecordsForAllOrigins() {
        WebKit.WebsiteDataStore.allowWebsiteDataRecordsForAllOrigins()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _allWebsiteDataTypesIncludingPrivate() -> Set<String> {
        allTypesIncludingPrivate
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _webPushPartition: String {
        @objc(_webPushPartition)
        get { _websiteDataStoreForSwift().configurationForSwift().ptr()[.WebPushPartitionString].description }
    }

    // Deprecated; does nothing.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _allowTLSCertificateChain(_ certificateChain: [Any], forHost host: String) {}

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _terminateNetworkProcess() {
        _websiteDataStoreForSwift().terminateNetworkProcess()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _sendNetworkProcessWillSuspendImminently() {
        _websiteDataStoreForSwift().sendNetworkProcessWillSuspendImminentlyForTesting()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _sendNetworkProcessDidResume() {
        _websiteDataStoreForSwift().sendNetworkProcessDidResume()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _synthesizeAppIsBackground(_ background: Bool) {
        _websiteDataStoreForSwift().networkProcessForSwift().ptr().synthesizeAppIsBackground(background)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _networkProcessIdentifier() -> pid_t {
        _websiteDataStoreForSwift().networkProcessForSwift().ptr().processID()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _perOriginStorageQuota: Int {
        @objc(_perOriginStorageQuota)
        get { 0 }
        @objc(_setPerOriginStorageQuota:)
        set {}
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _allowsCellularAccess: Bool {
        @objc(_allowsCellularAccess)
        get { true }
        @objc(_setAllowsCellularAccess:)
        set {}
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _allowsTLSFallback: Bool {
        @objc(_allowsTLSFallback)
        get { false }
        @objc(_setAllowsTLSFallback:)
        set {}
    }
}

// The resource load statistics members, each over an entry of WebKit.WebsiteDataStore (WebsiteDataStore+Statistics.swift).
//
// Every member is nonisolated and runs on the caller's thread; a block completes on the main run loop, where the network
// process reply arrives.
@objc(WKPrivateStatistics)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _scheduleCookieBlockingUpdate(_ completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift().scheduleCookieBlockingUpdate(consuming: .init { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _clearResourceLoadStatistics(_ completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift().scheduleClearInMemoryAndPersistent(.No, consuming: .init { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _statisticsDatabaseHasAllTables(_ completionHandler: @escaping @Sendable (Bool) -> Void) {
        _websiteDataStoreForSwift().statisticsDatabaseHasAllTables(completion: completionHandler)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _processStatisticsAndDataRecords(_ completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift().scheduleStatisticsAndDataRecordsProcessing(consuming: .init { completionHandler() })
    }
}

// Members that pass a completion handler made here to a C++ callee.
@objc(WKPrivateHandlers)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _closeDatabases(_ completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift().closeDatabases(consuming: .init(isolation: nil) { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _sendNetworkProcessPrepare(toSuspend completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift().sendNetworkProcessPrepareToSuspendForTesting(consuming: .init(isolation: nil) { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _countNonDefaultSessionSets(_ completionHandler: @escaping @Sendable (UInt64) -> Void) {
        _websiteDataStoreForSwift().countNonDefaultSessionSets(consuming: .init(isolation: nil) { count in completionHandler(count) })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _storeServiceWorkerRegistrations(_ completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift().storeServiceWorkerRegistrations(consuming: .init(isolation: nil) { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _runningOrTerminatingServiceWorkerCount(forTesting completionHandler: @escaping @Sendable (Int) -> Void) {
        _websiteDataStoreForSwift()
            .runningOrTerminatingServiceWorkerCountForTesting(
                consuming: .init(isolation: nil) { count in completionHandler(Int(count)) }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _loadersAwaitingWebProcessTransferCount(forTesting completionHandler: @escaping @Sendable (Int) -> Void) {
        _websiteDataStoreForSwift()
            .loadersAwaitingWebProcessTransferCountForTesting(
                consuming: .init(isolation: nil) { count in completionHandler(Int(count)) }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _getAllBackgroundFetchIdentifiers(_ completionHandler: @escaping @Sendable ([String]) -> Void) {
        let store = _websiteDataStoreForSwift()
        store.networkProcessForSwift().ptr()
            .getAllBackgroundFetchIdentifiers(
                store.sessionID(),
                consuming: .init(isolation: nil) { identifiers in
                    var result: [String] = []
                    for identifier in identifiers {
                        result.append(stringKeepingUnpairedSurrogates(identifier))
                    }
                    completionHandler(result)
                }
            )
    }
}

// Members whose Objective-C passed nil through a nonnull declaration, or returned nil from one: an implicitly unwrapped type
// keeps nil as nil, where `URL` would trap and `String` would turn it into the empty string.
@objc(WKPrivateNullable)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _logUserInteraction(_ domain: URL!, completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift().logUserInteraction(WTF.URL(domain as NSURL?), consuming: .init(isolation: nil) { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    nonisolated var _identifier: UUID! {
        identifier
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setPrevalentDomain(_ domain: URL!, completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift()
            .setPrevalentResource(WTF.URL(domain as NSURL?), consuming: .init(isolation: nil) { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _getIsPrevalentDomain(_ domain: URL!, completionHandler: @escaping @Sendable (Bool) -> Void) {
        _websiteDataStoreForSwift()
            .isPrevalentResource(WTF.URL(domain as NSURL?), consuming: .init(isolation: nil) { enabled in completionHandler(enabled) })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _clearPrevalentDomain(_ domain: URL!, completionHandler: @escaping @Sendable () -> Void) {
        _websiteDataStoreForSwift()
            .clearPrevalentResource(WTF.URL(domain as NSURL?), consuming: .init(isolation: nil) { completionHandler() })
    }

    // The first and third party swap places in the C++ callee, as they did in the Objective-C call.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _isRelationshipOnly(
        inDatabaseOnce firstPartyURL: URL!,
        thirdParty thirdPartyURL: URL!,
        completionHandler: @escaping @Sendable (Bool) -> Void
    ) {
        _websiteDataStoreForSwift()
            .isRelationshipOnlyInDatabaseOnce(
                WTF.URL(thirdPartyURL as NSURL?),
                WTF.URL(firstPartyURL as NSURL?),
                consuming: .init(isolation: nil) { result in completionHandler(result) }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _isRegistered(
        asSubresourceUnderFirstParty firstPartyURL: URL!,
        thirdParty thirdPartyURL: URL!,
        completionHandler: @escaping @Sendable (Bool) -> Void
    ) {
        _websiteDataStoreForSwift()
            .isRegisteredAsSubresourceUnder(
                WTF.URL(thirdPartyURL as NSURL?),
                WTF.URL(firstPartyURL as NSURL?),
                consuming: .init(isolation: nil) { enabled in completionHandler(enabled) }
            )
    }

    // A nil array is an empty one and a nil string the null string, as the Objective-C conversions made them. Each string goes
    // to WTF.String through its NSString, which keeps an unpaired surrogate that a Swift String's own UTF-8 would replace.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setStorageAccessPromptQuirk(
        forTesting topFrameDomain: Swift.String!,
        withSubFrameDomains subFrameDomains: [Swift.String]!,
        withTriggerPages triggerPages: [Swift.String]!,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        let store = _websiteDataStoreForSwift()
        guard store.isPersistent() else {
            completionHandler()
            return
        }
        store.setStorageAccessPromptQuirkForTesting(
            consuming: WTF.String(topFrameDomain as NSString?),
            consuming: websiteDataStrings(subFrameDomains),
            consuming: websiteDataStrings(triggerPages),
            consuming: .init(isolation: nil) { completionHandler() }
        )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _grantStorageAccess(
        forTesting topFrameDomain: Swift.String!,
        withSubFrameDomains subFrameDomains: [Swift.String]!,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        let store = _websiteDataStoreForSwift()
        guard store.isPersistent() else {
            completionHandler()
            return
        }
        store.grantStorageAccessForTesting(
            consuming: WTF.String(topFrameDomain as NSString?),
            consuming: websiteDataStrings(subFrameDomains),
            consuming: .init(isolation: nil) { completionHandler() }
        )
    }

    // Deprecated; does nothing, and answers nil as the Objective-C did.
    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    nonisolated var _boundInterfaceIdentifier: String! {
        @objc(_boundInterfaceIdentifier)
        get { nil }
        @objc(_setBoundInterfaceIdentifier:)
        set {}
    }

    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    nonisolated var _proxyConfiguration: [AnyHashable: Any]! {
        @objc(_proxyConfiguration)
        get { nil }
        @objc(_setProxyConfiguration:)
        set {}
    }

    // The block receives nil for a type that names no data type. A nil URL is a null one, and the result keeps an unpaired
    // surrogate.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _originDirectory(
        forTesting origin: URL!,
        topOrigin: URL!,
        type dataType: Swift.String!,
        completionHandler: @escaping @Sendable (Swift.String?) -> Void
    ) {
        guard let dataType, let type = websiteDataType(forName: dataType) else {
            completionHandler(nil)
            return
        }
        var clientOrigin = WebCore.ClientOrigin()
        clientOrigin.topOrigin = WebCore.SecurityOriginData.fromURLWithoutStrictOpaqueness(WTF.URL(topOrigin as NSURL?))
        clientOrigin.clientOrigin = WebCore.SecurityOriginData.fromURLWithoutStrictOpaqueness(WTF.URL(origin as NSURL?))
        WebKit.originDirectoryForTesting(
            _websiteDataStoreForSwift(),
            consuming: clientOrigin,
            WebKit.WebsiteDataTypeOptionSet(type),
            consuming: .init(isolation: nil) { (result: WTF.String) in
                completionHandler(stringKeepingUnpairedSurrogates(result))
            }
        )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _abortBackgroundFetch(_ identifier: Swift.String!, completionHandler: (@Sendable () -> Void)?) {
        let store = _websiteDataStoreForSwift()
        store.networkProcessForSwift().ptr()
            .abortBackgroundFetch(
                store.sessionID(),
                WTF.String(identifier as NSString?),
                consuming: .init(isolation: nil) { completionHandler?() }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _pauseBackgroundFetch(_ identifier: Swift.String!, completionHandler: (@Sendable () -> Void)?) {
        let store = _websiteDataStoreForSwift()
        store.networkProcessForSwift().ptr()
            .pauseBackgroundFetch(
                store.sessionID(),
                WTF.String(identifier as NSString?),
                consuming: .init(isolation: nil) { completionHandler?() }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _resumeBackgroundFetch(_ identifier: Swift.String!, completionHandler: (@Sendable () -> Void)?) {
        let store = _websiteDataStoreForSwift()
        store.networkProcessForSwift().ptr()
            .resumeBackgroundFetch(
                store.sessionID(),
                WTF.String(identifier as NSString?),
                consuming: .init(isolation: nil) { completionHandler?() }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _clickBackgroundFetch(_ identifier: Swift.String!, completionHandler: (@Sendable () -> Void)?) {
        let store = _websiteDataStoreForSwift()
        store.networkProcessForSwift().ptr()
            .clickBackgroundFetch(
                store.sessionID(),
                WTF.String(identifier as NSString?),
                consuming: .init(isolation: nil) { completionHandler?() }
            )
    }
}

@objc(WKPrivateMainActor)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    func _clearLoadedSubresourceDomains(for webView: WKWebView!) {
        guard let webView else {
            return
        }
        webView._protectedPage().get()?.clearLoadedSubresourceDomains()
    }
}

// The completion blocks of these members are main-actor isolated in the header. _fetchAllIdentifiers runs its callee's reply on the main run loop; the other two hop there.
@objc(WKPrivateMainActorHandlers)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _fetchAllIdentifiers(_ completionHandler: @escaping @MainActor @Sendable ([UUID]) -> Void) {
        WebKit.WebsiteDataStore.fetchAllDataStoreIdentifiers(
            consuming: .init(isolation: nil) { identifiers in
                var result: [UUID] = []
                for identifier in identifiers {
                    if let uuid = UUID(uuidString: identifier.toString().description) {
                        result.append(uuid)
                    }
                }
                MainActor.assumeIsolated { completionHandler(result) }
            }
        )
    }

    // FIXME: Answer on the calling thread when an @implementation member can call a block its header marks NS_SWIFT_UI_ACTOR
    // off the main actor.
    // swift-format-ignore: NoLeadingUnderscores
    @objc(_restoreData:completionHandler:)
    nonisolated func _restore(_ data: Data!, completionHandler: @escaping @MainActor @Sendable (Bool) -> Void) {
        WTF.ensureOnMainRunLoopWithBlock { MainActor.assumeIsolated { completionHandler(false) } }
    }

    // FIXME: Answer on the calling thread when an @implementation member can call a block its header marks NS_SWIFT_UI_ACTOR
    // off the main actor.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _fetchData(
        ofTypes dataTypes: Set<String>,
        completionHandler: @escaping @MainActor @Sendable (Data?) -> Void
    ) {
        WTF.ensureOnMainRunLoopWithBlock { MainActor.assumeIsolated { completionHandler(nil) } }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _isStorageSuspended(forTesting completionHandler: @escaping @MainActor @Sendable (Bool) -> Void) {
        _websiteDataStoreForSwift()
            .isStorageSuspendedForTesting(
                consuming: .init(isolation: nil) { result in
                    WTF.ensureOnMainRunLoopWithBlock { MainActor.assumeIsolated { completionHandler(result) } }
                }
            )
    }
}

private func websiteDataStrings(_ strings: [Swift.String]?) -> WebKit.WebsiteDataStringVector {
    var vector = WebKit.WebsiteDataStringVector()
    for string in strings ?? [] {
        vector.append(consuming: WTF.String(string as NSString?))
    }
    return vector
}
