// Copyright (C) 2014-2026 Apple Inc. All rights reserved.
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

import Synchronization
import WebKit_Internal
import wtf

// The data-management members of WebsiteDataStore.cpp that moved to Swift.
//
// Every entry below is nonisolated, holds no main-actor state and runs on the main run loop; the queue helpers in C++
// call their handlers back there.

// The persistent stores' general storage directories, each with its session. The C++ it replaces was a function-local
// MainRunLoopNeverDestroyed map. A `let` of a Sendable `Mutex` is nonisolated, so the global is not @MainActor (the
// generated header leaves a main-actor declaration out) and needs no `nonisolated(unsafe)`. The lock is never contended:
// both callers run on the main run loop.
private let activeGeneralStorageDirectories = Mutex<[Swift.String: UInt64]>([:])

/// Whether the directory was not in use already: false names a second store on one directory.
@_expose(Cxx)
@used
func addActiveGeneralStorageDirectory(_ directory: consuming WTF.String, _ sessionID: UInt64) -> Bool {
    assert(WTF.isMainRunLoop())
    let name = directory.description
    return activeGeneralStorageDirectories.withLock { $0.updateValue(sessionID, forKey: name) == nil }
}

@_expose(Cxx)
@used
func sessionOfActiveGeneralStorageDirectory(_ directory: consuming WTF.String) -> UInt64 {
    assert(WTF.isMainRunLoop())
    let name = directory.description
    return activeGeneralStorageDirectories.withLock { $0[name] } ?? 0
}

@_expose(Cxx)
@used
func removeActiveGeneralStorageDirectory(_ directory: consuming WTF.String) {
    assert(WTF.isMainRunLoop())
    let name = directory.description
    activeGeneralStorageDirectories.withLock { _ = $0.removeValue(forKey: name) }
}

/// Waits for every fetch source of one `fetchDataAndApply` and, in the last `done()`, hands the merged records to the apply box
/// (it replaces the C++ `CallbackAggregator`, which destroyed on the main run loop).
///
/// The count is explicit: one for the function
/// itself and one per source, taken before the source starts. Nonisolated and not `Sendable`: every completion that reaches it
/// runs on the main run loop (the network and web process replies, the salt storages, the isolated-site and enhanced-security
/// stores, ScreenTime, and the two queue helpers, which reply on the main run loop), as the C++ asserted, so it needs no hop and
/// no isolation claim. The compiler forbids sending it to another queue or task, but not capturing it in a `WTF.CompletionHandler`
/// (`isolation: nil`) that a C++ API may call elsewhere: each such handler here is made on
/// the main run loop, and its callee calls it back there. The last `done()` moves the apply box out and drops
/// it on the main run loop; a deinit with the apply box still set (a source dropped its handler) applies the
/// records inline, as the C++ destructor did (on the main run loop, which asserts). The store is held by the C++ forwarder's box
/// lambda, not here.
private final class WebsiteDataFetchAggregator {
    private var pending = 1
    private var collector = WebKit.WebsiteDataRecordCollector()
    private let options: WebKit.WebsiteDataFetchOptionSet
    private var apply: (@Sendable (consuming WebKit.WebsiteDataRecordVector) -> Void)?

    init(options: WebKit.WebsiteDataFetchOptionSet, apply: @escaping @Sendable (consuming WebKit.WebsiteDataRecordVector) -> Void) {
        self.options = options
        self.apply = apply
    }

    func retain() {
        assert(WTF.isMainRunLoop())
        pending += 1
    }

    func deliver(_ data: WebKit.WebsiteData) {
        assert(WTF.isMainRunLoop())
        collector.add(data, options)
        done()
    }

    func done() {
        assert(WTF.isMainRunLoop())
        pending -= 1
        guard pending == 0, let apply else { return }
        self.apply = nil
        let records = collector.takeRecords()
        apply(consume records) // the caller's completion, on the main run loop; the C++ box lambda posts the records on to its queue
    }

    // A source that dropped its handler uncalled: the C++ destructor applied the records, on the main run loop (a fetch
    // aggregator is dropped nowhere else today), as this does, from its own collector.
    deinit {
        guard let apply else { return }
        assert(WTF.isMainRunLoop())
        apply(collector.takeRecords())
    }
}

extension WebKit.WebsiteDataStore {
    /// The network process's loader asks it too, off the store's thread, so it takes no state.
    @cxx
    @implementation
    static func computeWebProcessAccessTypeForDataRemoval(
        _ dataTypes: WebKit.WebsiteDataTypeOptionSet,
        _ isNonPersistentStore: Bool
    ) -> WebKit.WebsiteDataStore.ProcessAccessType {
        if dataTypes.contains(.MemoryCache) || dataTypes.contains(.ResourceLoadStatistics) {
            return .OnlyIfLaunched
        }
        return .None
    }

    @cxx
    @implementation
    static func computeNetworkProcessAccessTypeForDataFetch(
        _ dataTypes: WebKit.WebsiteDataTypeOptionSet,
        _ isNonPersistentStore: Bool
    ) -> WebKit.WebsiteDataStore.ProcessAccessType {
        // The OptionSet is not a Sequence in Swift: the types the network process owns, as the C++ loop found them.
        if WebKit.WebsiteData.filter(dataTypes, .Network).isEmpty() {
            return .None
        }
        return isNonPersistentStore ? .OnlyIfLaunched : .Launch
    }

    @cxx
    @implementation
    static func computeWebProcessAccessTypeForDataFetch(
        _ dataTypes: WebKit.WebsiteDataTypeOptionSet,
        _ isNonPersistentStore: Bool
    ) -> WebKit.WebsiteDataStore.ProcessAccessType {
        dataTypes.contains(.MemoryCache) ? .OnlyIfLaunched : .None
    }

    @cxx
    @implementation
    static func computeNetworkProcessAccessTypeForDataRemoval(
        _ dataTypes: WebKit.WebsiteDataTypeOptionSet,
        _ isNonPersistentStore: Bool
    ) -> WebKit.WebsiteDataStore.ProcessAccessType {
        // The C++ looped over the types: a network type other than cookies, or cookies of a persistent store, ended it
        // with Launch; cookies of a non-persistent store, or memory cache, gave OnlyIfLaunched.
        let network = WebKit.WebsiteData.filter(dataTypes, .Network)
        let hasCookies = network.contains(.Cookies)
        if !network.isEmpty() && !network.containsOnly(WebKit.WebsiteDataTypeOptionSet(.Cookies)) {
            return .Launch
        }
        if hasCookies && !isNonPersistentStore {
            return .Launch
        }
        return hasCookies || dataTypes.contains(.MemoryCache) ? .OnlyIfLaunched : .None
    }

    // FIXME: The C++ did not remove resource load statistics in the web process for origin data removal, as TestRunner
    // might deadlock.
    @cxx
    @implementation
    static func computeWebProcessAccessTypeForDataRemovalWithRecords(
        _ dataTypes: WebKit.WebsiteDataTypeOptionSet
    ) -> WebKit.WebsiteDataStore.ProcessAccessType {
        dataTypes.contains(.MemoryCache) ? .OnlyIfLaunched : .None
    }
}

extension WebKit.WebsiteDataStore {
    // The C++ fetchData and fetchDataForRegistrableDomains forwarders' entry: their box lambda posts the records on to the
    // queue its caller named, so the Swift calls the box on the main run loop.
    @cxx
    @implementation
    func fetchDataAndApply(
        _ types: WebKit.WebsiteDataTypeOptionSet,
        _ options: WebKit.WebsiteDataFetchOptionSet,
        _ box: WebKit.WebsiteDataRecordVectorHandlerBox
    ) {
        fetchData(types: types, options: options) { (records: consuming WebKit.WebsiteDataRecordVector) in
            unsafe box(consuming: consume records) // U5(main run loop): the handler's queue
        }
    }

    // The fetch (the C++ fetchDataAndApply). The caller is the main run loop; `completion` is called on the main run loop
    // from the last `done()`.
    nonisolated func fetchData(
        types: WebKit.WebsiteDataTypeOptionSet,
        options: WebKit.WebsiteDataFetchOptionSet,
        completion: @escaping @Sendable (consuming WebKit.WebsiteDataRecordVector) -> Void
    ) {
        assert(WTF.isMainRunLoop())
        WebKit.LogChannel.Storage().releaseLog
            .log("WebsiteDataStore::fetchDataAndApply started to fetch data for session \(self.sessionID().toUInt64())")
        let aggregator = WebsiteDataFetchAggregator(options: options, apply: completion)
        let persistent = isPersistent()

        if types.contains(.DiskCache) {
            aggregator.retain()
            fetchMediaCacheOriginsOnQueue(consuming: .init(isolation: nil) { (data: WebKit.WebsiteData) in aggregator.deliver(data) })
        }

        let networkAccess = WebKit.WebsiteDataStore.computeNetworkProcessAccessTypeForDataFetch(types, !persistent)
        if networkAccess == .Launch {
            _ = networkProcessForSwift()
        }
        if networkAccess != .None && hasNetworkProcess() {
            aggregator.retain()
            networkProcessForSwift().ptr()
                .fetchWebsiteData(
                    sessionID(),
                    types,
                    options,
                    consuming: .init(isolation: nil) { (data: WebKit.WebsiteData) in aggregator.deliver(data) }
                )
        }

        let webAccess = WebKit.WebsiteDataStore.computeWebProcessAccessTypeForDataFetch(types, !persistent)
        if webAccess != .None {
            let processes = processesForSwift()
            for process in processes {
                if webAccess == .OnlyIfLaunched && process.ptr().state() != WebKit.WebProcessProxy.State.Running {
                    continue
                }
                aggregator.retain()
                process.ptr()
                    .fetchWebsiteData(
                        sessionID(),
                        types,
                        consuming: .init(isolation: nil) { (data: WebKit.WebsiteData) in aggregator.deliver(data) }
                    )
            }
        }

        if types.contains(.DeviceIdHashSalt) {
            aggregator.retain()
            deviceIdHashSaltStorageForSwift().ptr()
                .getDeviceIdHashSaltOrigins(
                    consuming: .init(isolation: nil) { origins in
                        let origins = origins
                        var data = WebKit.WebsiteData()
                        for origin in origins {
                            data.entries.append(consuming: WebKit.WebsiteData.Entry(origin, .DeviceIdHashSalt, 0))
                        }
                        aggregator.deliver(data)
                    }
                )
        }

        if types.contains(.MediaKeys) && persistent {
            aggregator.retain()
            fetchMediaKeysOriginsOnQueue(consuming: .init(isolation: nil) { (data: WebKit.WebsiteData) in aggregator.deliver(data) })
        }

        #if WTF_PLATFORM_COCOA
        if types.contains(.ScreenTime) && persistent {
            aggregator.retain()
            WebKit.ScreenTimeWebsiteDataSupport.getScreenTimeURLs(
                configurationForSwift().ptr().identifier(),
                consuming: .init(isolation: nil) { urls in
                    let urls = urls
                    var data = WebKit.WebsiteData()
                    for url in urls {
                        data.entries.append(consuming: WebKit.WebsiteData.Entry(WebCore.SecurityOriginData.fromURL(url), .ScreenTime, 0))
                    }
                    aggregator.deliver(data)
                }
            )
        }
        #endif

        #if ENABLE_ENCRYPTED_MEDIA
        if types.contains(.MediaKeys) {
            aggregator.retain()
            mediaKeysHashSaltStorageForSwift().ptr()
                .getDeviceIdHashSaltOrigins(
                    consuming: .init(isolation: nil) { origins in
                        let origins = origins
                        var data = WebKit.WebsiteData()
                        for origin in origins {
                            data.entries.append(consuming: WebKit.WebsiteData.Entry(origin, .MediaKeys, 0))
                        }
                        aggregator.deliver(data)
                    }
                )
        }
        #endif

        if types.contains(.EnhancedSecurityRecord) {
            aggregator.retain()
            fetchAllEnhancedSecuritySites(
                consuming: .init(isolation: nil) { sites in
                    let sites = sites
                    var data = WebKit.WebsiteData()
                    for site in sites {
                        data.entries.append(
                            consuming: WebKit.WebsiteData.Entry(
                                WebCore.SecurityOriginData(WTF.String("https"), WebKit.ResourceLoadStatisticsStore.string(site), nil),
                                .EnhancedSecurityRecord,
                                0
                            )
                        )
                    }
                    aggregator.deliver(data)
                }
            )
        }

        if types.contains(.IsolatedSiteRecord) {
            aggregator.retain()
            isolatedSiteStoreForSwift().ptr()
                .allDomains(
                    consuming: .init(isolation: nil) { domains in
                        let domains = domains
                        var data = WebKit.WebsiteData()
                        for domain in domains {
                            data.entries.append(
                                consuming: WebKit.WebsiteData.Entry(
                                    WebCore.SecurityOriginData(WTF.String("https"), WebKit.ResourceLoadStatisticsStore.string(domain), nil),
                                    .IsolatedSiteRecord,
                                    0
                                )
                            )
                        }
                        aggregator.deliver(data)
                    }
                )
        }

        aggregator.done()
    }
}

/// Waits for every source of one `removeData` and, in the last `done()`, logs and calls the caller's completion (it replaces
/// the C++ `MainRunLoopCallbackAggregator`).
///
/// Shaped as the fetch's aggregator, and for the same reason nonisolated and not `Sendable`: every source's completion runs
/// on the main run loop (the process replies, the salt storages, the isolated-site and enhanced-security stores, and the two
/// queue helpers, which reply there), so it needs no hop. The count is explicit: one for the function itself, one per source.
/// The last `done()` logs and calls the completion, which it moves out first. The store is held by the C++ forwarder's box lambda
/// (not here), so the aggregator keeps the session identifier for the log, as the C++ lambda did. A deinit with the completion
/// still set (a source dropped its handler) completes inline on the main run loop, as the C++ destructor did, and posts it
/// from another thread, the block capturing only values that are `Sendable`.
private final class WebsiteDataRemovalAggregator {
    private var pending = 1
    private var completion: (@Sendable () -> Void)?
    private let sessionID: UInt64
    private let finished: Swift.String

    init(sessionID: UInt64, finished: Swift.String, completion: @escaping @Sendable () -> Void) {
        self.sessionID = sessionID
        self.finished = finished
        self.completion = completion
    }

    func retain() {
        assert(WTF.isMainRunLoop())
        pending += 1
    }

    func done() {
        assert(WTF.isMainRunLoop())
        pending -= 1
        guard pending == 0, let completion else { return }
        self.completion = nil
        finishRemoval(finished, sessionID, completion)
    }

    // A source that dropped its handler uncalled: the C++ destructor ran the completion on the main run loop.
    deinit {
        guard let completion else { return }
        let finished = finished
        let sessionID = sessionID
        if WTF.isMainRunLoop() {
            finishRemoval(finished, sessionID, completion)
        } else {
            websiteDataCallOnMainRunLoop { finishRemoval(finished, sessionID, completion) }
        }
    }
}

private func finishRemoval(_ finished: Swift.String, _ sessionID: UInt64, _ completion: @Sendable () -> Void) {
    WebKit.LogChannel.Storage().releaseLog.log("\(finished, privacy: .public) \(sessionID)")
    completion()
}

extension WebKit.WebsiteDataStore {
    // The C++ removeData forwarder's entry (it keeps the `Function` for the web extensions' callers and makes the box).
    @cxx
    @implementation
    func removeDataAndCall(
        _ types: WebKit.WebsiteDataTypeOptionSet,
        _ modifiedSince: WTF.WallTime,
        _ box: WebKit.VoidHandlerBox
    ) {
        removeData(types: types, modifiedSince: modifiedSince) {
            unsafe box() // U5(main run loop): the handler's queue
        }
    }

    // The removal of everything modified since a time (the C++ removeData). The caller is the main run loop; `completion` is
    // called on the main run loop from the last `done()`.
    fileprivate nonisolated func removeData(
        types: WebKit.WebsiteDataTypeOptionSet,
        modifiedSince: WTF.WallTime,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        WebKit.LogChannel.Storage().releaseLog
            .log(
                "WebsiteDataStore::removeData started to delete data modified since \(modifiedSince.secondsSinceEpoch().value()) for session \(self.sessionID().toUInt64())"
            )
        let aggregator = WebsiteDataRemovalAggregator(
            sessionID: sessionID().toUInt64(),
            finished: "WebsiteDataStore::removeData finished deleting modified data for session",
            completion: completion
        )
        let persistent = isPersistent()

        if types.contains(.DiskCache) {
            aggregator.retain()
            removeMediaCacheOnQueue(modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })
        }

        let webAccess = WebKit.WebsiteDataStore.computeWebProcessAccessTypeForDataRemoval(types, !persistent)
        let networkAccess = WebKit.WebsiteDataStore.computeNetworkProcessAccessTypeForDataRemoval(types, !persistent)
        // Terminate web processes to avoid new data being created during deletion.
        if webAccess != .None || networkAccess != .None {
            clearProcessPoolCachesForRemoval()
        }

        if webAccess != .None {
            let processes = processesForSwift()
            for process in processes {
                if webAccess == .OnlyIfLaunched && process.ptr().state() != WebKit.WebProcessProxy.State.Running {
                    continue
                }
                aggregator.retain()
                process.ptr()
                    .deleteWebsiteData(sessionID(), types, modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })
            }
        }

        aggregator.retain()
        removeDataInNetworkProcess(networkAccess, types, modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })

        if types.contains(.DeviceIdHashSalt) || types.contains(.Cookies) {
            aggregator.retain()
            deviceIdHashSaltStorageForSwift().ptr()
                .deleteDeviceIdHashSaltOriginsModifiedSince(modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })
        }

        #if ENABLE_ENCRYPTED_MEDIA
        if types.contains(.MediaKeys) || types.contains(.Cookies) {
            aggregator.retain()
            mediaKeysHashSaltStorageForSwift().ptr()
                .deleteDeviceIdHashSaltOriginsModifiedSince(modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })
        }
        #endif

        if types.contains(.MediaKeys) && persistent {
            aggregator.retain()
            removeMediaKeysStorageOnQueue(modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })
        }

        if types.contains(.SearchFieldRecentSearches) && persistent {
            aggregator.retain()
            removeRecentSearches(modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })
        }

        #if WTF_PLATFORM_COCOA
        if types.contains(.ScreenTime) && persistent {
            WebKit.ScreenTimeWebsiteDataSupport.removeScreenTimeDataWithInterval(modifiedSince, configurationForSwift().ptr())
        }
        #endif

        if types.contains(.EnhancedSecurityRecord) && persistent {
            aggregator.retain()
            removeAllEnhancedSecuritySites(consuming: .init(isolation: nil) { aggregator.done() })
        }

        if types.contains(.IsolatedSiteRecord) {
            aggregator.retain()
            let siteStore = isolatedSiteStoreForSwift()
            if modifiedSince.secondsSinceEpoch().value() <= 0 {
                siteStore.ptr().removeAllSites(consuming: .init(isolation: nil) { aggregator.done() })
            } else {
                siteStore.ptr().removeSitesUpdatedSince(modifiedSince, consuming: .init(isolation: nil) { aggregator.done() })
            }
        }

        aggregator.done()
    }
}

// The tracking-prevention reads of the store's private members. All run on the
// main run loop, as the C++ did; pure reads, no state held.
extension WebKit.WebsiteDataStore {
    @cxx
    @implementation
    func defaultTrackingPreventionEnabled() -> Bool {
        if let enabledOverride = Optional(fromCxx: configurationForSwift().ptr().defaultTrackingPreventionEnabledOverride()) {
            return enabledOverride
        }
        #if WTF_PLATFORM_COCOA
        return WebKit.doesAppHaveTrackingPreventionEnabled()
        #else
        return false
        #endif
    }

    @cxx
    @implementation
    func trackingPreventionEnabled() -> Bool {
        if m_trackingPreventionEnabled == .Default {
            return defaultTrackingPreventionEnabled()
        }
        return m_trackingPreventionEnabled == .Yes
    }

    @cxx
    @implementation
    func timeBasedEvictionMode() -> WebKit.TimeBasedEvictionMode {
        #if WTF_PLATFORM_COCOA
        let isBrowserOrRunningTest = WebKit.isFullWebBrowserOrRunningTest()
        #else
        let isBrowserOrRunningTest = false
        #endif
        if !isBrowserOrRunningTest || trackingPreventionEnabled() {
            return .Disabled
        }
        return configurationForSwift().ptr().timeBasedEvictionMode()
    }

    @cxx
    @implementation
    func resourceLoadStatisticsDebugMode() -> Bool {
        m_trackingPreventionDebugMode
    }
}

// Settings read from the store's pages on the main run loop; each holds nothing past its return.
extension WebKit.WebsiteDataStore {
    #if ENABLE_OPT_IN_PARTITIONED_COOKIES
    @cxx
    @implementation
    func computeIsOptInCookiePartitioningEnabled() -> Bool {
        let pages = pagesForSwift()
        // Keep the flag unchanged when all pages are gone.
        if pages.isEmpty(), let cached = Optional(fromCxx: m_cachedIsOptInCookiePartitioningEnabled) {
            return cached
        }
        for page in pages where page.ptr().preferences().optInPartitionedCookiesEnabled() {
            return true
        }
        return false
    }
    #endif

    @cxx
    @implementation
    func computeSiteIsolationHighValueFraudTargetDomainsEnabled() -> Bool {
        let pages = pagesForSwift()
        for page in pages {
            let preferences = page.ptr().preferences()
            if preferences.siteIsolationEnabled() && preferences.siteIsolationSharedProcessEnabled()
                && preferences.siteIsolationHighValueFraudTargetDomainsEnabled()
            {
                return true
            }
        }
        return false
    }
}

// The media keys storage's per-origin directories: one per origin, named by the salted encoding of the origin. These run
// on the store's queue and read no store state.
private func mediaKeyFile(in originDirectory: WTF.String) -> WTF.String {
    WebKit.fileSystemPathByAppendingComponent(originDirectory, WTF.String("SecureStop.plist"))
}

extension WebKit.WebsiteDataStore {
    @cxx
    @implementation
    static func mediaKeysStorageOrigins(_ mediaKeysStorageDirectory: WTF.String) -> WebKit.WebsiteDataOriginVector {
        assert(!mediaKeysStorageDirectory.isEmpty())
        var origins = WebKit.WebsiteDataOriginVector()
        let originDirectoryNames = WTF.FileSystemImpl.listDirectory(mediaKeysStorageDirectory)
        for originDirectoryName in originDirectoryNames {
            let originDirectory = WebKit.fileSystemPathByAppendingComponent(mediaKeysStorageDirectory, originDirectoryName)
            if !WTF.FileSystemImpl.fileExists(mediaKeyFile(in: originDirectory)) {
                continue
            }
            let originFile = WebKit.fileSystemPathByAppendingComponent(originDirectory, WTF.String("origin"))
            if let origin = Optional(fromCxx: WebCore.StorageUtilities.readOriginFromFile(originFile)) {
                origins.append(consuming: origin.clientOrigin)
            }
        }
        return origins
    }

    @cxx
    @implementation
    static func removeMediaKeysStorage(_ mediaKeysStorageDirectory: WTF.String, _ modifiedSince: WTF.WallTime) {
        assert(!mediaKeysStorageDirectory.isEmpty())
        let originDirectoryNames = WTF.FileSystemImpl.listDirectory(mediaKeysStorageDirectory)
        for originDirectoryName in originDirectoryNames {
            let originDirectory = WebKit.fileSystemPathByAppendingComponent(mediaKeysStorageDirectory, originDirectoryName)
            let keysFile = mediaKeyFile(in: originDirectory)
            guard let modificationTime = Optional(fromCxx: WTF.FileSystemImpl.fileModificationTime(keysFile)) else {
                continue
            }
            if modificationTime.secondsSinceEpoch().value() < modifiedSince.secondsSinceEpoch().value() {
                continue
            }
            _ = WTF.FileSystemImpl.deleteFile(keysFile)
            _ = WTF.FileSystemImpl.deleteFile(
                WebKit.fileSystemPathByAppendingComponent(originDirectory, WTF.String("origin"))
            )
            _ = WTF.FileSystemImpl.deleteEmptyDirectory(originDirectory)
        }
    }
}

// Directory resolution runs on the store's queue, on a copy of the configuration's directories.
private func resolve(_ directory: inout WTF.String) {
    if !directory.isEmpty() {
        directory = WebKit.resolveAndCreateReadWriteDirectory(directory)
    }
}

/// Moves media keys storage from its old layout (one directory per origin under `directory`) into the `v1` directory,
/// under the salted names, and returns that directory with the salt the names use.
private func migrateMediaKeysStorageIfNecessary(_ directory: WTF.String) -> (directory: WTF.String, salt: WTF.FileSystemImpl.Salt) {
    if directory.isEmpty() {
        return (WTF.String(""), WTF.FileSystemImpl.Salt())
    }

    let versionName = WTF.String("v1")
    let versionDirectory = WebKit.fileSystemPathByAppendingComponent(directory, versionName)
    let saltPath = WebKit.fileSystemPathByAppendingComponent(versionDirectory, WTF.String("salt"))
    let salt = Optional(fromCxx: WTF.FileSystemImpl.readOrMakeSalt(saltPath)) ?? WTF.FileSystemImpl.Salt()

    // Migrate existing data to new version directory.
    let originDirectoryNames = WTF.FileSystemImpl.listDirectory(directory)
    for name in originDirectoryNames {
        if name == versionName {
            continue
        }
        guard let originData = Optional(fromCxx: WebKit.securityOriginDataFromDatabaseIdentifier(name)) else {
            continue
        }

        let originDirectory = WebKit.fileSystemPathByAppendingComponent(directory, name)
        if !WTF.FileSystemImpl.fileExists(mediaKeyFile(in: originDirectory)) {
            _ = WTF.FileSystemImpl.deleteEmptyDirectory(originDirectory)
            continue
        }

        let newOriginDirectory = WebKit.fileSystemPathByAppendingComponent(
            versionDirectory,
            WebCore.StorageUtilities.encodeSecurityOriginForFileName(salt, originData)
        )
        if WTF.FileSystemImpl.moveFile(originDirectory, newOriginDirectory) {
            _ = WebCore.StorageUtilities.writeOriginToFile(
                WebKit.fileSystemPathByAppendingComponent(newOriginDirectory, WTF.String("origin")),
                WebCore.ClientOrigin(topOrigin: originData, clientOrigin: originData)
            )
        }
    }

    return (versionDirectory, salt)
}

extension WebKit.WebsiteDataStore {
    @cxx
    @implementation
    static func resolveDirectories(
        _ unresolvedDirectories: WebKit.WebsiteDataStoreConfiguration.Directories
    ) -> WebKit.ResolvedDirectories {
        var directories = unresolvedDirectories
        var mediaKeysStorageSalt = WTF.FileSystemImpl.Salt()
        resolve(&directories.mediaCacheDirectory)

        if !directories.mediaKeysStorageDirectory.isEmpty() {
            let migrated = migrateMediaKeysStorageIfNecessary(directories.mediaKeysStorageDirectory)
            mediaKeysStorageSalt = migrated.salt
            directories.mediaKeysStorageDirectory = migrated.directory
            resolve(&directories.mediaKeysStorageDirectory)
        }

        resolve(&directories.indexedDBDatabaseDirectory)
        resolve(&directories.alternativeServicesDirectory)
        resolve(&directories.localStorageDirectory)
        resolve(&directories.deviceIdHashSaltsStorageDirectory)
        #if ENABLE_ENCRYPTED_MEDIA
        resolve(&directories.mediaKeysHashSaltsStorageDirectory)
        #endif
        resolve(&directories.networkCacheDirectory)
        resolve(&directories.resourceLoadStatisticsDirectory)
        resolve(&directories.serviceWorkerRegistrationDirectory)
        resolve(&directories.javaScriptConfigurationDirectory)
        resolve(&directories.cacheStorageDirectory)
        resolve(&directories.hstsStorageDirectory)
        resolve(&directories.generalStorageDirectory)
        resolve(&directories.searchFieldHistoryDirectory)
        // The C++ resolved this directory twice, and each call creates it and issues a sandbox extension.
        resolve(&directories.generalStorageDirectory)

        if !directories.cookieStorageFile.isEmpty() {
            let resolvedCookieDirectory = WebKit.resolveAndCreateReadWriteDirectory(
                WTF.FileSystemImpl.parentPath(directories.cookieStorageFile)
            )
            directories.cookieStorageFile = WebKit.fileSystemPathByAppendingComponent(
                resolvedCookieDirectory,
                WTF.FileSystemImpl.pathFileName(directories.cookieStorageFile)
            )
        }

        #if ENABLE_CONTENT_EXTENSIONS
        resolve(&directories.resourceMonitorThrottlerDirectory)
        #endif
        resolve(&directories.enhancedSecurityDirectory)
        resolve(&directories.isolatedSitesDirectory)
        return WebKit.ResolvedDirectories(directories: directories, mediaKeysStorageSalt: mediaKeysStorageSalt)
    }
}

#if compiler(>=6.4) && !canImport(Darwin)
extension WebKit.WebsiteDataCompletionHandler: CxxConsumingCompletionHandler {
    typealias Argument = WebKit.WebsiteData
}

extension WebKit.WebsiteDataValueCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebKit.WebsiteData
}

extension WebKit.SecurityOriginDataHashSetCompletionHandler: CxxConsumingCompletionHandler {
    typealias Argument = WebKit.SecurityOriginDataHashSet
}

extension WebKit.WebsiteDataRegistrableDomainVectorCompletionHandler: CxxConsumingCompletionHandler {
    typealias Argument = WebKit.WebsiteDataRegistrableDomainVector
}
#endif
