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
import wtf

// The testing members of WKWebsiteDataStore, its WKPrivateTesting category (declared in WKWebsiteDataStorePrivate.h).
//
// Every member is nonisolated and runs on the caller's thread.

@objc(WKPrivateTesting)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _networkProcessHasEntitlement(forTesting entitlement: String) -> Bool {
        _websiteDataStoreForSwift().networkProcessHasEntitlementForTesting(WTF.String(entitlement))
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setPrivateTokenIPC(forTesting enabled: Bool) {
        _websiteDataStoreForSwift().setPrivateTokenIPCForTesting(enabled)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _hasServiceWorkerBackgroundActivityForTesting() -> Bool {
        _websiteDataStoreForSwift().hasServiceWorkerBackgroundActivityForTesting()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setHighValueFraudTargetDomains(forTesting domains: [String]) {
        var vector = WebKit.WebsiteDataStringVector()
        for domain in domains {
            vector.append(consuming: WTF.String(domain))
        }
        _websiteDataStoreForSwift().setHighValueFraudTargetDomainsForTesting(consuming: vector)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setMaximumIsolatedSiteCount(forTesting count: Int) {
        _websiteDataStoreForSwift().setMaximumIsolatedSiteCountForTesting(count)
    }

    // The block members: the block is the store's completion handler, called once from the C++ member's completion on
    // the thread the C++ called it from (the main run loop, an IPC reply), with a handler made here.
    // FIXME: Move these C++ members to Swift when Swift can send a message with an async reply and import the user agent
    // quirk's controller.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setUserAgentStringQuirk(
        forTesting domain: String,
        withUserAgent userAgent: String,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        _websiteDataStoreForSwift()
            .setUserAgentStringQuirkForTesting(
                WTF.String(domain),
                WTF.String(userAgent),
                consuming: .init { completionHandler() }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setLinkDecorationFilteringData(
        forTesting queryParameters: [String],
        completionHandler: @escaping @Sendable () -> Void
    ) {
        var vector = WebKit.WebsiteDataStringVector()
        for parameter in queryParameters {
            vector.append(consuming: WTF.String(parameter))
        }
        _websiteDataStoreForSwift().setLinkDecorationFilteringDataForTesting(consuming: vector, consuming: .init { completionHandler() })
    }

    // The time the statistics store takes as now, moved on.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setResourceLoadStatisticsTimeAdvance(
        forTesting time: TimeInterval,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        _websiteDataStoreForSwift()
            .setResourceLoadStatisticsTimeAdvanceForTesting(
                WTF.Seconds(time),
                consuming: .init { completionHandler() }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _canPrefetchDNS(
        forTesting completionHandler: @escaping @Sendable (Bool) -> Void
    ) {
        _websiteDataStoreForSwift().canPrefetchDNSForTesting(consuming: .init { (result: Bool) in completionHandler(result) })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _prefetchedDNSHostnameCount(
        forTesting completionHandler: @escaping @Sendable (Int) -> Void
    ) {
        _websiteDataStoreForSwift()
            .prefetchedDNSHostnameCountForTesting(
                consuming: .init { (count: UInt64) in completionHandler(Int(truncatingIfNeeded: count)) }
            )
    }

    // The signals the store holds for a site as the raw bits of the set, or nil when it holds none.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _isolatedSiteSignals(forTesting url: URL) -> NSNumber? {
        guard let signals = Optional(fromCxx: _websiteDataStoreForSwift().isolatedSiteSignalsForTesting(WTF.URL(url))) else {
            return nil
        }
        return NSNumber(value: signals.toRaw())
    }

    // The name of the mode the store's third-party cookie blocking is in. The Objective-C returned "Invalid" after a switch that
    // names every mode, which only a value outside the enum reaches.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _thirdPartyCookieBlockingModeForTesting: String {
        switch _websiteDataStoreForSwift().thirdPartyCookieBlockingMode() {
        case .All: "All"
        case .AllExceptBetweenAppBoundDomains: "AllExceptBetweenAppBoundDomains"
        case .AllExceptManagedDomains: "AllExceptManagedDomains"
        #if ENABLE_OPT_IN_PARTITIONED_COOKIES
        case .AllExceptPartitioned: "AllExceptPartitioned"
        #endif
        case .AllOnSitesWithoutUserInteraction: "AllOnSitesWithoutUserInteraction"
        case .OnlyAccordingToPerDomainPolicy: "OnlyAccordingToPerDomainPolicy"
        @unknown default: "Invalid"
        }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _makeNextNetworkProcessLaunchFailForTesting() {
        WebKit.WebsiteDataStore.makeNextNetworkProcessLaunchFailForTesting()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _setNetworkProcessSuspensionAllowed(forTesting allowed: Bool) {
        WebKit.NetworkProcessProxy.setSuspensionAllowedForTesting(allowed)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _setCachedProcessSuspensionDelay(forTesting delayInSeconds: Double) {
        WebKit.WebsiteDataStore.setCachedProcessSuspensionDelayForTesting(WTF.Seconds(delayInSeconds))
    }

    // The C++ member exists on the iOS family only; elsewhere the Objective-C ran the handler at once.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setBackupExclusionPeriod(
        forTesting seconds: Double,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        #if WTF_PLATFORM_MAC
        completionHandler()
        #else
        _websiteDataStoreForSwift().setBackupExclusionPeriodForTesting(WTF.Seconds(seconds), consuming: .init { completionHandler() })
        #endif
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setResourceLoadStatisticsTestingCallback(_ callback: (@Sendable (WKWebsiteDataStore, String) -> Void)?) {
        let store = _websiteDataStoreForSwift()
        guard store.isPersistent() else {
            return
        }
        guard let callback else {
            store.setStatisticsTestingCallback(consuming: .init())
            return
        }
        store.setStatisticsTestingCallback(
            consuming: .init { [self] (event: WTF.String) in callback(self, stringKeepingUnpairedSurrogates(event)) }
        )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _persistedSites: [URL] {
        @objc(_persistedSites)
        get {
            var sites: [URL] = []
            let urls = _websiteDataStoreForSwift().persistedSiteURLVector()
            for site in urls {
                if let url = site.createNSURL().get() as URL? {
                    sites.append(url)
                }
            }
            return sites
        }
        @objc(_setPersistedSites:)
        set {
            var vector = WebKit.PersistedSiteURLVector()
            for site in newValue {
                vector.append(consuming: WTF.URL(site))
            }
            _websiteDataStoreForSwift().setPersistedSiteURLVector(consuming: vector)
        }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _getResourceLoadStatisticsDataSummary(
        _ completionHandler: @escaping @Sendable ([_WKResourceLoadStatisticsThirdParty]) -> Void
    ) {
        _websiteDataStoreForSwift()
            .getResourceLoadStatisticsDataSummary(
                consuming: .init { (domains: consuming WebKit.ITPThirdPartyDataVector) in
                    var result: [_WKResourceLoadStatisticsThirdParty] = []
                    for domain in domains {
                        if let wrapped = WebKit.WebsiteDataStore.createThirdPartyDataObject(consuming: domain).get().wrapper()
                            as? _WKResourceLoadStatisticsThirdParty
                        {
                            result.append(wrapped)
                        }
                    }
                    completionHandler(result)
                }
            )
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setThirdPartyCookieBlockingMode(
        _ enabled: Bool,
        onlyOnSitesWithoutUserInteraction: Bool,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        var mode = WebCore.ThirdPartyCookieBlockingMode.OnlyAccordingToPerDomainPolicy
        if enabled {
            mode = onlyOnSitesWithoutUserInteraction ? .AllOnSitesWithoutUserInteraction : .All
        }
        _websiteDataStoreForSwift()
            .setResourceLoadStatisticsShouldBlockThirdPartyCookiesForTesting(enabled, mode, consuming: .init { completionHandler() })
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated var _configuration: _WKWebsiteDataStoreConfiguration {
        guard
            let wrapper = _websiteDataStoreForSwift().copyConfigurationObject().get().wrapper() as? _WKWebsiteDataStoreConfiguration
        else {
            preconditionFailure("The configuration's wrapper is not a _WKWebsiteDataStoreConfiguration")
        }
        return wrapper
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _forceNetworkProcessToTaskSuspendForTesting() {
        WebKit.NetworkProcessProxy.forceTaskSuspendForTesting(_websiteDataStoreForSwift())
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _setServiceWorkerOverridePreferences(_ preferences: WKPreferences!) {
        guard let preferences else {
            _websiteDataStoreForSwift().clearServiceWorkerOverridePreferences()
            return
        }
        _websiteDataStoreForSwift().setServiceWorkerOverridePreferencesFromObject(preferences._apiObject)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _networkProcessExists() -> Bool {
        WebKit.NetworkProcessProxy.existsForDataStore(_websiteDataStoreForSwift())
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _defaultNetworkProcessExists() -> Bool {
        WebKit.NetworkProcessProxy.defaultNetworkProcessExists()
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _trustServer(forLocalPCMTesting serverTrust: SecTrust!) {
        _websiteDataStoreForSwift().allowTLSCertificateChainForLocalPCMTesting(serverTrust)
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _getAppBadge(forTesting completionHandler: @escaping @Sendable (NSNumber?) -> Void) {
        _websiteDataStoreForSwift()
            .getAppBadgeForTesting(
                consuming: .init { badge in
                    completionHandler(Optional(fromCxx: badge).map { NSNumber(value: $0) })
                }
            )
    }

    // A build without ENGINEERING_BUILD has no flags to ask about and answers nil.
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _isSecurityFlagEnabledInNetworkProcess(
        forTesting flagName: String,
        completionHandler: @escaping @Sendable (NSNumber?) -> Void
    ) {
        #if ENGINEERING_BUILD
        _websiteDataStoreForSwift().networkProcessForSwift().ptr()
            .isSecurityFlagEnabledForTesting(
                WTF.String(flagName as NSString?),
                consuming: .init { enabled in
                    completionHandler(Optional(fromCxx: enabled).map { NSNumber(value: $0) })
                }
            )
        #else
        completionHandler(nil)
        #endif
    }
}

// No header declares these two (TestWebKitAPI redeclares the first), so they are plain Objective-C-visible members of the class.
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    @objc(_setPrivateClickMeasurementPrivateRelayEnforcementEnabled:)
    nonisolated func _setPrivateClickMeasurementPrivateRelayEnforcementEnabled(_ enabled: Bool) {
        _websiteDataStoreForSwift().setPrivateClickMeasurementPrivateRelayEnforcement(enabled)
    }

    // swift-format-ignore: NoLeadingUnderscores
    @objc(_setPrivateClickMeasurementDebugModeEnabledForTesting:)
    nonisolated func _setPrivateClickMeasurementDebugModeEnabledForTesting(_ enabled: Bool) {
        _websiteDataStoreForSwift().setPrivateClickMeasurementDebugMode(enabled)
    }
}
