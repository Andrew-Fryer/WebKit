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

// The WKSettings category of _WKWebsiteDataStoreConfiguration (declared beside the main @interface in
// _WKWebsiteDataStoreConfiguration.h): its members that do not raise an Objective-C exception. The 20 raising members
// and their 18 getters are in the WKDirectories category (WebKitCocoaEntries), which cannot raise under a Swift frame built
// with C++ interoperability.
//
// Each member is nonisolated, as the Objective-C it replaces was; none calls a main-actor declaration. The configuration is
// single-owner state a client sets up before it makes a data store from it.

@objc(WKSettings)
@implementation
extension _WKWebsiteDataStoreConfiguration {
    @objc(persistent)
    var isPersistent: Bool {
        @objc(isPersistent)
        get { _configurationForSwift().isPersistent() }
    }

    // String and URL properties: one tag subscript read, one C++ setter each.

    var sourceApplicationBundleIdentifier: String? {
        get { _configurationForSwift()[.SourceApplicationBundleIdentifier].description }
        set { _configurationForSwift().setSourceApplicationBundleIdentifier(consuming: wtfString(newValue)) }
    }

    var sourceApplicationSecondaryIdentifier: String? {
        get { _configurationForSwift()[.SourceApplicationSecondaryIdentifier].description }
        set { _configurationForSwift().setSourceApplicationSecondaryIdentifier(consuming: wtfString(newValue)) }
    }

    var boundInterfaceIdentifier: String? {
        get { _configurationForSwift()[.BoundInterfaceIdentifier].description }
        set { _configurationForSwift().setBoundInterfaceIdentifier(consuming: wtfString(newValue)) }
    }

    var dataConnectionServiceType: String? {
        get { _configurationForSwift()[.DataConnectionServiceType].description }
        set { _configurationForSwift().setDataConnectionServiceType(consuming: wtfString(newValue)) }
    }

    var webPushPartitionString: String? {
        get { _configurationForSwift()[.WebPushPartitionString].description }
        set { _configurationForSwift().setWebPushPartitionString(consuming: wtfString(newValue)) }
    }

    var pcmMachServiceName: String? {
        get { _configurationForSwift()[.PcmMachServiceName].description }
        @objc(setPCMMachServiceName:)
        set { _configurationForSwift().setPCMMachServiceName(consuming: wtfString(newValue)) }
    }

    var webPushMachServiceName: String? {
        get { _configurationForSwift()[.WebPushMachServiceName].description }
        @objc(setWebPushMachServiceName:)
        set { _configurationForSwift().setWebPushMachServiceName(consuming: wtfString(newValue)) }
    }

    var additionalDomainsWithUserInteractionForTesting: String? {
        get { _configurationForSwift()[.AdditionalDomainsWithUserInteractionForTesting].description }
        set { _configurationForSwift().setAdditionalDomainsWithUserInteractionForTesting(consuming: wtfString(newValue)) }
    }

    var httpProxy: URL? {
        get { _configurationForSwift()[.HttpProxy].createNSURL().get() as URL? }
        @objc(setHTTPProxy:)
        set { _configurationForSwift().setHTTPProxy(consuming: wtfURL(newValue)) }
    }

    var httpsProxy: URL? {
        get { _configurationForSwift()[.HttpsProxy].createNSURL().get() as URL? }
        @objc(setHTTPSProxy:)
        set { _configurationForSwift().setHTTPSProxy(consuming: wtfURL(newValue)) }
    }

    var standaloneApplicationURL: URL? {
        get { _configurationForSwift()[.StandaloneApplicationURL].createNSURL().get() as URL? }
        set { _configurationForSwift().setStandaloneApplicationURL(consuming: wtfURL(newValue)) }
    }

    // Bool and unsigned properties: one C++ accessor pair each.

    var deviceManagementRestrictionsEnabled: Bool {
        get { _configurationForSwift().deviceManagementRestrictionsEnabled() }
        set { _configurationForSwift().setDeviceManagementRestrictionsEnabled(newValue) }
    }

    var networkCacheSpeculativeValidationEnabled: Bool {
        get { _configurationForSwift().networkCacheSpeculativeValidationEnabled() }
        set { _configurationForSwift().setNetworkCacheSpeculativeValidationEnabled(newValue) }
    }

    var fastServerTrustEvaluationEnabled: Bool {
        get { _configurationForSwift().fastServerTrustEvaluationEnabled() }
        set { _configurationForSwift().setFastServerTrustEvaluationEnabled(newValue) }
    }

    var allowsCellularAccess: Bool {
        get { _configurationForSwift().allowsCellularAccess() }
        set { _configurationForSwift().setAllowsCellularAccess(newValue) }
    }

    var legacyTLSEnabled: Bool {
        get { _configurationForSwift().legacyTLSEnabled() }
        set { _configurationForSwift().setLegacyTLSEnabled(newValue) }
    }

    var preventsSystemHTTPProxyAuthentication: Bool {
        get { _configurationForSwift().preventsSystemHTTPProxyAuthentication() }
        set { _configurationForSwift().setPreventsSystemHTTPProxyAuthentication(newValue) }
    }

    var requiresSecureHTTPSProxyConnection: Bool {
        get { _configurationForSwift().requiresSecureHTTPSProxyConnection() }
        set { _configurationForSwift().setRequiresSecureHTTPSProxyConnection(newValue) }
    }

    var shouldRunServiceWorkersOnMainThreadForTesting: Bool {
        get { _configurationForSwift().shouldRunServiceWorkersOnMainThreadForTesting() }
        set { _configurationForSwift().setShouldRunServiceWorkersOnMainThreadForTesting(newValue) }
    }

    var resourceLoadStatisticsDebugModeEnabled: Bool {
        get { _configurationForSwift().resourceLoadStatisticsDebugModeEnabled() }
        set { _configurationForSwift().setResourceLoadStatisticsDebugModeEnabled(newValue) }
    }

    var serviceWorkerProcessTerminationDelayEnabled: Bool {
        get { _configurationForSwift().serviceWorkerProcessTerminationDelayEnabled() }
        set { _configurationForSwift().setServiceWorkerProcessTerminationDelayEnabled(newValue) }
    }

    var suppressesConnectionTerminationOnSystemChange: Bool {
        get { _configurationForSwift().suppressesConnectionTerminationOnSystemChange() }
        set { _configurationForSwift().setSuppressesConnectionTerminationOnSystemChange(newValue) }
    }

    var allowsServerPreconnect: Bool {
        get { _configurationForSwift().allowsServerPreconnect() }
        set { _configurationForSwift().setAllowsServerPreconnect(newValue) }
    }

    var enableInAppBrowserPrivacyForTesting: Bool {
        get { _configurationForSwift().enableInAppBrowserPrivacyForTesting() }
        set { _configurationForSwift().setEnableInAppBrowserPrivacyForTesting(newValue) }
    }

    var allowsHSTSWithUntrustedRootCertificate: Bool {
        get { _configurationForSwift().allowsHSTSWithUntrustedRootCertificate() }
        set { _configurationForSwift().setAllowsHSTSWithUntrustedRootCertificate(newValue) }
    }

    var allLoadsBlockedByDeviceManagementRestrictionsForTesting: Bool {
        get { _configurationForSwift().allLoadsBlockedByDeviceManagementRestrictionsForTesting() }
        set { _configurationForSwift().setAllLoadsBlockedByDeviceManagementRestrictionsForTesting(newValue) }
    }

    var qualifiedServerTrustDebugEnabledForTesting: Bool {
        get { _configurationForSwift().qualifiedServerTrustDebugEnabledForTesting() }
        set { _configurationForSwift().setQualifiedServerTrustDebugEnabledForTesting(newValue) }
    }

    var perOriginStorageQuota: Int {
        get { Int(truncatingIfNeeded: _configurationForSwift().perOriginStorageQuota()) }
        set { _configurationForSwift().setPerOriginStorageQuota(UInt64(truncatingIfNeeded: newValue)) }
    }

    var testSpeedMultiplier: Int {
        get { Int(_configurationForSwift().testSpeedMultiplier()) }
        set { _configurationForSwift().setTestSpeedMultiplier(UInt32(truncatingIfNeeded: newValue)) }
    }

    // swift-format-ignore: NeverUseImplicitlyUnwrappedOptionals
    var identifier: UUID! {
        // nil for a configuration made without an identifier, though the header says nonnull.
        get { Optional(fromCxx: _configurationForSwift().identifier()).map { $0.createNSUUID().get()! as UUID } }
    }

    // Optional numbers: nil is the C++ optional's empty state.

    var lastModificationTimeUpdateIntervalOverride: NSNumber? {
        get {
            Optional(fromCxx: _configurationForSwift().lastModificationTimeUpdateIntervalOverride()).map { NSNumber(value: $0.seconds()) }
        }
        set {
            _configurationForSwift()
                .setLastModificationTimeUpdateIntervalOverride((newValue.map { .init(WTF.Seconds($0.doubleValue)) } ?? .init()))
        }
    }

    var timeBasedEvictionIntervalOverride: NSNumber? {
        get { Optional(fromCxx: _configurationForSwift().timeBasedEvictionIntervalOverride()).map { NSNumber(value: $0.seconds()) } }
        set {
            _configurationForSwift().setTimeBasedEvictionIntervalOverride((newValue.map { .init(WTF.Seconds($0.doubleValue)) } ?? .init()))
        }
    }

    var standardVolumeCapacity: NSNumber? {
        get { Optional(fromCxx: _configurationForSwift().standardVolumeCapacity()).map { NSNumber(value: $0) } }
        set { _configurationForSwift().setStandardVolumeCapacity((newValue.map { .init($0.uint64Value) } ?? .init())) }
    }

    var volumeCapacityOverride: NSNumber? {
        get { Optional(fromCxx: _configurationForSwift().volumeCapacityOverride()).map { NSNumber(value: $0) } }
        set { _configurationForSwift().setVolumeCapacityOverride((newValue.map { .init($0.uint64Value) } ?? .init())) }
    }

    var defaultTrackingPreventionEnabledOverride: NSNumber? {
        get { Optional(fromCxx: _configurationForSwift().defaultTrackingPreventionEnabledOverride()).map { NSNumber(value: $0) } }
        set { _configurationForSwift().setDefaultTrackingPreventionEnabledOverride((newValue.map { .init($0.boolValue) } ?? .init())) }
    }

    // The C++ reads and writes one field for both of these (the service worker registration count), as the Objective-C did.

    var overrideServiceWorkerRegistrationCountTestingValue: Int {
        get { Int(Optional(fromCxx: _configurationForSwift().overrideServiceWorkerRegistrationCountTestingValue()) ?? 0) }
        set { _configurationForSwift().setOverrideServiceWorkerRegistrationCountTestingValue(UInt32(truncatingIfNeeded: newValue)) }
    }

    var overridePersistentNotificationMinimumLifetimeForTesting: Int {
        get { Int(Optional(fromCxx: _configurationForSwift().overridePersistentNotificationMinimumLifetimeForTesting()) ?? 0) }
        set { _configurationForSwift().setOverridePersistentNotificationMinimumLifetimeForTesting(UInt32(truncatingIfNeeded: newValue)) }
    }

    // Enumerations and durations.

    var unifiedOriginStorageLevel: _WKUnifiedOriginStorageLevel {
        get {
            switch _configurationForSwift().unifiedOriginStorageLevel() {
            case .None: .none
            case .Basic: .basic
            case .Standard: .standard
            @unknown default: .none
            }
        }
        set {
            switch newValue {
            case .none: _configurationForSwift().setUnifiedOriginStorageLevel(.None)
            case .basic: _configurationForSwift().setUnifiedOriginStorageLevel(.Basic)
            case .standard: _configurationForSwift().setUnifiedOriginStorageLevel(.Standard)
            @unknown default: break
            }
        }
    }

    var timeBasedEvictionMode: _WKTimeBasedEvictionMode {
        get {
            switch _configurationForSwift().timeBasedEvictionMode() {
            case .Disabled: .disabled
            case .ServiceWorkerRegistrationsOnly: .serviceWorkerRegistrationsOnly
            case .AllTypes: .allTypes
            @unknown default: .disabled
            }
        }
        set {
            switch newValue {
            case .disabled: _configurationForSwift().setTimeBasedEvictionMode(.Disabled)
            case .serviceWorkerRegistrationsOnly: _configurationForSwift().setTimeBasedEvictionMode(.ServiceWorkerRegistrationsOnly)
            case .allTypes: _configurationForSwift().setTimeBasedEvictionMode(.AllTypes)
            @unknown default: break
            }
        }
    }

    var timeBasedEvictionThreshold: TimeInterval {
        get { _configurationForSwift().timeBasedEvictionThreshold().seconds() }
        set { _configurationForSwift().setTimeBasedEvictionThreshold(WTF.Seconds(newValue)) }
    }

    // Properties the C++ configuration no longer keeps: reads give nil or false and writes are dropped.

    var applicationCacheDirectory: URL? {
        get { nil }
        set {}
    }

    var applicationCacheFlatFileSubdirectoryName: String? {
        get { nil }
        set {}
    }

    // The property is declared with this name in the header.
    // swift-format-ignore: NoLeadingUnderscores
    var _shouldAcceptInsecureCertificatesForWebSockets: Bool {
        get { false }
        @objc(_setShouldAcceptInsecureCertificatesForWebSockets:)
        set {}
    }

    var isDeclarativeWebPushEnabled: Bool {
        get {
            #if ENABLE_DECLARATIVE_WEB_PUSH
            _configurationForSwift().isDeclarativeWebPushEnabled()
            #else
            false
            #endif
        }
        set {
            #if ENABLE_DECLARATIVE_WEB_PUSH
            _configurationForSwift().setIsDeclarativeWebPushEnabled(newValue)
            #endif
        }
    }
}

// nil is the null string and the null URL, as the Objective-C implicit conversions made it.
private func wtfString(_ string: String?) -> WTF.String {
    string.map { WTF.String($0) } ?? WTF.String()
}

private func wtfURL(_ url: URL?) -> WTF.URL {
    WTF.URL(url as NSURL?)
}
