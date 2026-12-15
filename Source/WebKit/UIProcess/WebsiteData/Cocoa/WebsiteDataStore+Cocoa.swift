// Copyright (C) 2015-2025 Apple Inc. All rights reserved.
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
import Synchronization
internal import WebCore
import WebKit_Internal
import os
import wtf

private let defaultBrowserTotalQuotaRatio = 0.8
private let defaultBrowserOriginQuotaRatio = 0.6
private let defaultAppTotalQuotaRatio = 0.2
private let defaultAppOriginQuotaRatio = 0.15

extension WebKit {
    @cxx
    @implementation
    static func experimentalFeatureEnabled(_ key: WTF.String, _ defaultValue: Bool) -> Bool {
        let defaults = UserDefaults.standard
        let defaultsKey = "WebKitExperimental\(key.description)"
        if defaults.object(forKey: defaultsKey) != nil {
            return defaults.bool(forKey: defaultsKey)
        }
        return defaultValue
    }
}

extension WebKit.WebsiteDataStore {
    @cxx
    @implementation
    static func defaultUnifiedOriginStorageLevel() -> WebKit.UnifiedOriginStorageLevel {
        .Standard
    }

    @cxx
    @implementation
    func platformDestroy() {
    }

    // The cache is not synchronised.
    @cxx
    @implementation
    func thirdPartyCookieBlockingMode() -> WebCore.ThirdPartyCookieBlockingMode {
        let mode: WebCore.ThirdPartyCookieBlockingMode
        if let cachedMode = Optional(fromCxx: cachedThirdPartyCookieBlockingMode()) {
            mode = cachedMode
        } else {
            let blockingDisabled = WebKit.experimentalFeatureEnabled(WebKit.WebsiteDataStore.thirdPartyCookieBlockingDisabledKey(), false)
            mode = blockingDisabled ? .AllOnSitesWithoutUserInteraction : .All
            cacheThirdPartyCookieBlockingMode(mode)
        }
        #if ENABLE_OPT_IN_PARTITIONED_COOKIES
        // AllExceptPartitioned needs CFN_COOKIE_ACCEPTS_POLICY_PARTITION.
        if !WebKit.cfnCookieAcceptsPolicyPartition && mode == .AllExceptPartitioned {
            fatalError("AllExceptPartitioned needs CFN_COOKIE_ACCEPTS_POLICY_PARTITION")
        }
        #endif
        return mode
    }
}

// The quota ratios are always set, so the C++ members that return them as std::optional wrap these.
@_expose(Cxx)
func defaultOriginQuotaRatioValue() -> Double {
    WebKit.isFullWebBrowserOrRunningTest() ? defaultBrowserOriginQuotaRatio : defaultAppOriginQuotaRatio
}

@_expose(Cxx)
func defaultTotalQuotaRatioValue() -> Double {
    WebKit.isFullWebBrowserOrRunningTest() ? defaultBrowserTotalQuotaRatio : defaultAppTotalQuotaRatio
}

// MARK: - Default directories
//
// Every function below is nonisolated and may run on any thread. The URLs are lazily initialised lets of Sendable types.

private let directoryLog = Logger(subsystem: "com.apple.WebKit", category: "Storage")

private func applicationOrProcessIdentifier() -> Swift.String {
    let identifier = Bundle.main.bundleIdentifier
    let processName = ProcessInfo.processInfo.processName
    // SafariForWebKitDevelopment has the same bundle identifier as Safari, but it does not have the privilege to
    // access Safari's paths.
    if identifier == "com.apple.Safari" && processName == "SafariForWebKitDevelopment" {
        return processName
    }
    return identifier ?? processName
}

private func appendingApplicationIdentifierIfUncontained(_ url: URL) -> URL {
    if WebKit.processHasContainer() {
        return url
    }
    return url.appendingPathComponent(applicationOrProcessIdentifier(), isDirectory: true)
}

private func userDirectory(_ directory: FileManager.SearchPathDirectory) -> URL {
    guard let url = try? FileManager.default.url(for: directory, in: .userDomainMask, appropriateFor: nil, create: false) else {
        preconditionFailure("The user's directory does not exist")
    }
    return url
}

private let libraryRootURL = userDirectory(.libraryDirectory)

private let webKitLibraryURL = libraryRootURL.appendingPathComponent("WebKit", isDirectory: true)

private let tempDirectoryURL = appendingApplicationIdentifierIfUncontained(
    URL(fileURLWithPath: NSTemporaryDirectory(), isDirectory: true)
)
.appendingPathComponent("WebKit", isDirectory: true)

private let cacheDirectoryURL = appendingApplicationIdentifierIfUncontained(
    userDirectory(.cachesDirectory)
)
.appendingPathComponent("WebKit", isDirectory: true)

private let websiteDataDirectoryURL = appendingApplicationIdentifierIfUncontained(
    webKitLibraryURL
)
.appendingPathComponent("WebsiteData", isDirectory: true)

private func path(of url: URL, appending name: Swift.String, creating: Bool) -> WTF.String {
    let url = url.appendingPathComponent(name, isDirectory: true)
    if creating {
        do {
            try FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        } catch {
            directoryLog.debug("Failed to create directory \(url.path)")
        }
    }
    return makeWTFString(url.absoluteURL.path)
}

// As FileSystem::pathByAppendingComponents: a "/" before each component, except the first when the base ends in one.
func pathByAppendingComponents(_ base: Swift.String, _ components: Swift.String...) -> Swift.String {
    var result = base
    for (index, component) in components.enumerated() {
        result += index == 0 && base.hasSuffix("/") ? component : "/" + component
    }
    return result
}

private func tempDirectory(_ name: Swift.String, creating: Bool = true) -> WTF.String {
    path(of: tempDirectoryURL, appending: name, creating: creating)
}

private func cacheDirectory(_ name: Swift.String, creating: Bool = true) -> WTF.String {
    path(of: cacheDirectoryURL, appending: name, creating: creating)
}

private func websiteDataDirectory(_ name: Swift.String, creating: Bool = true) -> WTF.String {
    path(of: websiteDataDirectoryURL, appending: name, creating: creating)
}

// The user's Library directory, which the C++ platformSetNetworkParameters (Mac) takes the default cookie file from.
@_expose(Cxx)
func libraryRootDirectory() -> WTF.String {
    makeWTFString(libraryRootURL.absoluteURL.path)
}

// The base directory, when given, wins; otherwise the directory comes from `fallback`.
private func directory(
    _ base: WTF.String,
    _ component: Swift.String,
    fallback: () -> WTF.String
) -> WTF.String {
    if base.isEmpty() {
        return fallback()
    }
    return makeWTFString(pathByAppendingComponents(base.description, component))
}

private let oldGeneralStorageMigrated = Mutex<Bool>(false)

private func moveOldGeneralStorage(to directory: Swift.String) {
    let oldDirectory = cacheDirectory("Storage", creating: false).description
    let fileManager = FileManager.default
    if let files = try? fileManager.contentsOfDirectory(atPath: oldDirectory) {
        for fileName in files where !fileName.isEmpty {
            try? fileManager.moveItem(atPath: oldDirectory + "/" + fileName, toPath: directory + "/" + fileName)
        }
    }
    try? fileManager.removeItem(atPath: oldDirectory)
}

extension WebKit.WebsiteDataStore {
    @cxx
    @implementation
    static func defaultCookieStorageFile(_ baseDirectory: WTF.String) -> WTF.String {
        if baseDirectory.isEmpty() {
            return WTF.String()
        }
        return makeWTFString(pathByAppendingComponents(baseDirectory.description, "Cookies", "Cookies.binarycookies"))
    }

    @cxx
    @implementation
    static func defaultSearchFieldHistoryDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "SearchHistory") { websiteDataDirectory("SearchHistory") }
    }

    @cxx
    @implementation
    static func defaultCacheStorageDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "CacheStorage") { cacheDirectory("CacheStorage") }
    }

    @cxx
    @implementation
    static func defaultGeneralStorageDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "Origins") {
            let directory = websiteDataDirectory("Default")
            // This is the old storage directory, and there might be files left here. Whichever call comes first moves
            // them, and the others wait for it, as dispatch_once did.
            oldGeneralStorageMigrated.withLock { migrated in
                if !migrated {
                    migrated = true
                    moveOldGeneralStorage(to: directory.description)
                }
            }
            return directory
        }
    }

    @cxx
    @implementation
    static func defaultNetworkCacheDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "NetworkCache") { cacheDirectory("NetworkCache") }
    }

    @cxx
    @implementation
    static func defaultAlternativeServicesDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "AlternativeServices") { cacheDirectory("AlternativeServices", creating: false) }
    }

    @cxx
    @implementation
    static func defaultHSTSStorageDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "HSTS") { cacheDirectory("HSTS") }
    }

    @cxx
    @implementation
    static func defaultMediaCacheDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "MediaCache") { tempDirectory("MediaCache") }
    }

    @cxx
    @implementation
    static func defaultIndexedDBDatabaseDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "IndexedDB") { websiteDataDirectory("IndexedDB") }
    }

    @cxx
    @implementation
    static func defaultIsolatedSitesDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "IsolatedSites") { websiteDataDirectory("IsolatedSites", creating: false) }
    }

    @cxx
    @implementation
    static func defaultServiceWorkerRegistrationDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "ServiceWorkers") { cacheDirectory("ServiceWorkers") }
    }

    @cxx
    @implementation
    static func defaultLocalStorageDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "LocalStorage") { websiteDataDirectory("LocalStorage") }
    }

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    static func defaultMediaKeysHashSaltsStorageDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "MediaKeysHashSalts") { websiteDataDirectory("MediaKeysHashSalts") }
    }
    #endif

    @cxx
    @implementation
    static func defaultMediaKeysStorageDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "MediaKeys") { websiteDataDirectory("MediaKeys") }
    }

    @cxx
    @implementation
    static func defaultDeviceIdHashSaltsStorageDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "DeviceIdHashSalts") { websiteDataDirectory("DeviceIdHashSalts") }
    }

    @cxx
    @implementation
    static func defaultWebSQLDatabaseDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "WebSQL") { websiteDataDirectory("WebSQL", creating: false) }
    }

    @cxx
    @implementation
    static func defaultResourceLoadStatisticsDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "ResourceLoadStatistics") { websiteDataDirectory("ResourceLoadStatistics") }
    }

    @cxx
    @implementation
    static func defaultJavaScriptConfigurationDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "JavaScriptCoreDebug") { tempDirectory("JavaScriptCoreDebug", creating: false) }
    }

    @cxx
    @implementation
    static func defaultResourceMonitorThrottlerDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "ResourceMonitorThrottler") { websiteDataDirectory("ResourceMonitorThrottler", creating: false) }
    }

    @cxx
    @implementation
    static func defaultEnhancedSecurityDirectory(_ baseDirectory: WTF.String) -> WTF.String {
        directory(baseDirectory, "EnhancedSecurity") { websiteDataDirectory("EnhancedSecurity", creating: false) }
    }
}

// The store's root, where each identified store has a directory. The C++ fetchAllDataStoreIdentifiers and
// defaultWebsiteDataStoreDirectory call this.
@_expose(Cxx)
func defaultWebsiteDataStoreRootDirectory() -> WTF.String {
    makeWTFString(
        appendingApplicationIdentifierIfUncontained(webKitLibraryURL)
            .appendingPathComponent("WebsiteDataStore", isDirectory: true).absoluteURL.path
    )
}

// MARK: - Network parameters
//
// The function runs on the main run loop, where platformSetNetworkParameters runs, and reads only UserDefaults, which is
// thread safe.

/// Fills the values of `platformSetNetworkParameters` that come from the user defaults.
///
/// The preference names are the generated `WebPreferencesKey` strings (a `const String&` return does not import
/// safely). The C++ forwarder keeps what builds a `URL` from a string, moves a `SandboxExtension::Handle` or reads the
/// store.
@_expose(Cxx)
func setNetworkParametersFromDefaults(_ parameters: inout WebKit.WebsiteDataStoreParameters, _ isSafari: Bool) {
    var sameSiteStrictEnforcementEnabled = WebCore.SameSiteStrictEnforcementEnabled.No
    var firstPartyWebsiteDataRemovalMode = WebCore.FirstPartyWebsiteDataRemovalMode.AllButCookies
    if WebKit.experimentalFeatureEnabled(makeWTFString("IsSameSiteStrictEnforcementEnabled"), false) {
        sameSiteStrictEnforcementEnabled = .Yes
    }

    if WebKit.experimentalFeatureEnabled(makeWTFString("IsFirstPartyWebsiteDataRemovalDisabled"), false) {
        firstPartyWebsiteDataRemovalMode = .None
    } else if internalDebugFeatureEnabled("IsFirstPartyWebsiteDataRemovalReproTestingEnabled") {
        firstPartyWebsiteDataRemovalMode = .AllButCookiesReproTestingTimeout
    } else if internalDebugFeatureEnabled("IsFirstPartyWebsiteDataRemovalLiveOnTestingEnabled") {
        firstPartyWebsiteDataRemovalMode = .AllButCookiesLiveOnTestingTimeout
    }

    parameters.networkSessionParameters.shouldLogCookieInformation = UserDefaults.standard.bool(forKey: "WebKitLogCookieInformation")
    parameters.networkSessionParameters.resourceLoadStatisticsParameters.shouldIncludeLocalhost = isSafari
    parameters.networkSessionParameters.resourceLoadStatisticsParameters.sameSiteStrictEnforcementEnabled = sameSiteStrictEnforcementEnabled
    parameters.networkSessionParameters.resourceLoadStatisticsParameters.firstPartyWebsiteDataRemovalMode = firstPartyWebsiteDataRemovalMode
    parameters.networkSessionParameters.resourceLoadStatisticsParameters.exemptAllowlistedCookiesFromITP =
        internalDebugFeatureEnabled("ExemptAllowlistedCookiesFromItp")
    parameters.networkSessionParameters.enablePrivateClickMeasurementDebugMode =
        WebKit.experimentalFeatureEnabled(makeWTFString("PrivateClickMeasurementDebugModeEnabled"), false)
    parameters.networkSessionParameters.enablePrivateClickMeasurementPrivateRelayEnforcement =
        WebKit.experimentalFeatureEnabled(makeWTFString("PrivateClickMeasurementPrivateRelayEnforcementEnabled"), false)
}

private func internalDebugFeatureEnabled(_ key: Swift.String) -> Bool {
    UserDefaults.standard.bool(forKey: "InternalDebug\(key)")
}

// MARK: - Screen Time
//
// Any thread (pure); removeScreenTimeData's history callback calls it.

private let fullStop: unichar = 0x2E

/// Whether `host` is `domain` or a subdomain of it, by `-[NSString hasSuffix:]` as the Objective-C++ it replaces did.
@_expose(Cxx)
func screenTimeHostIsInDomain(_ host: NSString?, _ domain: NSString) -> Bool {
    guard let host, host.hasSuffix(domain as String) else {
        return false
    }
    let suffixOffset = host.length - domain.length
    return suffixOffset == 0 || host.character(at: suffixOffset - 1) == fullStop
}

// MARK: - Additional domains with user interaction

private func isASCIIWhitespace(_ unit: UInt16) -> Bool {
    unit == 0x20 || unit == 0x0A || unit == 0x09 || unit == 0x0D || unit == 0x0C
}

private func addHost(_ units: [UInt16], to result: inout WebKit.RegistrableDomainHashSet) {
    let origin = WebCore.SecurityOriginData(WTF.String("https"), WTF.String(utf16Units: units), nil)
    let domain = WebCore.RegistrableDomain(origin)
    if !domain.isEmpty() {
        WebKit.addRegistrableDomain(&result, domain)
    }
}

private func addCommaDelimitedHosts(_ units: [UInt16], to result: inout WebKit.RegistrableDomainHashSet) {
    for part in units.split(separator: 0x2C, omittingEmptySubsequences: true) {
        let trimmed = part.drop { isASCIIWhitespace($0) }.reversed().drop { isASCIIWhitespace($0) }.reversed()
        addHost(Array(trimmed), to: &result)
    }
}

private func utf16Units(of string: NSString) -> [UInt16] {
    (0..<string.length).map { string.character(at: $0) }
}

extension WebKit.WebsiteDataStore {
    @cxx
    @implementation
    func platformAdditionalDomainsWithUserInteraction() -> WebKit.RegistrableDomainHashSet {
        var result = WebKit.RegistrableDomainHashSet()
        let testing = configurationForSwift().ptr()[.AdditionalDomainsWithUserInteractionForTesting].utf16Units
        if !testing.isEmpty {
            addCommaDelimitedHosts(testing, to: &result)
            return result
        }
        let value = UserDefaults.standard.object(forKey: "WebKitDebugAdditionalDomainsWithUserInteraction")
        if let hosts = value as? NSArray {
            for case let host as NSString in hosts {
                addHost(utf16Units(of: host), to: &result)
            }
        } else if let string = value as? NSString {
            addCommaDelimitedHosts(utf16Units(of: string), to: &result)
        }
        return result
    }
}
