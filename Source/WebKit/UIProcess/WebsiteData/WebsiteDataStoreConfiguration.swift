// Copyright (C) 2018-2021 Apple Inc. All rights reserved.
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

import WebKit_Internal
import wtf

extension WebKit.WebsiteDataStoreConfiguration {
    @cxx
    @implementation
    static func defaultTimeBasedEvictionMode() -> WebKit.TimeBasedEvictionMode {
        .AllTypes
    }

    @cxx
    @implementation
    func initializePaths() {
        let cacheDirectory = m_baseCacheDirectory
        let dataDirectory = m_baseDataDirectory

        setCacheStorageDirectory(consuming: WebKit.WebsiteDataStore.defaultCacheStorageDirectory(cacheDirectory))
        setNetworkCacheDirectory(consuming: WebKit.WebsiteDataStore.defaultNetworkCacheDirectory(cacheDirectory))
        setMediaCacheDirectory(consuming: WebKit.WebsiteDataStore.defaultMediaCacheDirectory(cacheDirectory))
        setHSTSStorageDirectory(consuming: WebKit.WebsiteDataStore.defaultHSTSStorageDirectory(cacheDirectory))

        setAlternativeServicesDirectory(consuming: WebKit.WebsiteDataStore.defaultAlternativeServicesDirectory(dataDirectory))
        setIndexedDBDatabaseDirectory(consuming: WebKit.WebsiteDataStore.defaultIndexedDBDatabaseDirectory(dataDirectory))
        setIsolatedSitesDirectory(consuming: WebKit.WebsiteDataStore.defaultIsolatedSitesDirectory(dataDirectory))
        setServiceWorkerRegistrationDirectory(consuming: WebKit.WebsiteDataStore.defaultServiceWorkerRegistrationDirectory(dataDirectory))
        setWebSQLDatabaseDirectory(consuming: WebKit.WebsiteDataStore.defaultWebSQLDatabaseDirectory(dataDirectory))
        setLocalStorageDirectory(consuming: WebKit.WebsiteDataStore.defaultLocalStorageDirectory(dataDirectory))
        setMediaKeysStorageDirectory(consuming: WebKit.WebsiteDataStore.defaultMediaKeysStorageDirectory(dataDirectory))
        setResourceLoadStatisticsDirectory(consuming: WebKit.WebsiteDataStore.defaultResourceLoadStatisticsDirectory(dataDirectory))
        setDeviceIdHashSaltsStorageDirectory(consuming: WebKit.WebsiteDataStore.defaultDeviceIdHashSaltsStorageDirectory(dataDirectory))
        #if ENABLE_ENCRYPTED_MEDIA
        setMediaKeysHashSaltsStorageDirectory(consuming: WebKit.WebsiteDataStore.defaultMediaKeysHashSaltsStorageDirectory(dataDirectory))
        #endif
        setJavaScriptConfigurationDirectory(consuming: WebKit.WebsiteDataStore.defaultJavaScriptConfigurationDirectory(dataDirectory))
        setGeneralStorageDirectory(consuming: WebKit.WebsiteDataStore.defaultGeneralStorageDirectory(dataDirectory))
        #if WTF_PLATFORM_COCOA
        setCookieStorageFile(consuming: WebKit.WebsiteDataStore.defaultCookieStorageFile(dataDirectory))
        setSearchFieldHistoryDirectory(consuming: WebKit.WebsiteDataStore.defaultSearchFieldHistoryDirectory(dataDirectory))
        setEnhancedSecurityDirectory(consuming: WebKit.WebsiteDataStore.defaultEnhancedSecurityDirectory(dataDirectory))
        #endif

        #if ENABLE_CONTENT_EXTENSIONS
        setResourceMonitorThrottlerDirectory(consuming: WebKit.WebsiteDataStore.defaultResourceMonitorThrottlerDirectory(dataDirectory))
        #endif
    }

    // The copy leaves out the memory footprint notification thresholds, as the C++ did.
    @cxx
    @implementation
    func copy() -> WebKit.RefWebsiteDataStoreConfiguration {
        let copy = WebKit.WebsiteDataStoreConfiguration.createWithoutPaths(m_isPersistent)
        let target = copy.get()

        target.m_baseCacheDirectory = m_baseCacheDirectory
        target.m_baseDataDirectory = m_baseDataDirectory
        target.m_directories = m_directories
        target.m_serviceWorkerProcessTerminationDelayEnabled = m_serviceWorkerProcessTerminationDelayEnabled
        target.m_fastServerTrustEvaluationEnabled = m_fastServerTrustEvaluationEnabled
        target.m_networkCacheSpeculativeValidationEnabled = m_networkCacheSpeculativeValidationEnabled
        target.m_staleWhileRevalidateEnabled = m_staleWhileRevalidateEnabled
        target.m_unifiedOriginStorageLevel = m_unifiedOriginStorageLevel
        target.m_perOriginStorageQuota = m_perOriginStorageQuota
        target.m_originQuotaRatio = m_originQuotaRatio
        target.m_totalQuotaRatio = m_totalQuotaRatio
        target.m_standardVolumeCapacity = m_standardVolumeCapacity
        target.m_volumeCapacityOverride = m_volumeCapacityOverride
        target.m_sourceApplicationBundleIdentifier = m_sourceApplicationBundleIdentifier
        target.m_sourceApplicationSecondaryIdentifier = m_sourceApplicationSecondaryIdentifier
        target.m_httpProxy = m_httpProxy
        target.m_httpsProxy = m_httpsProxy
        target.m_deviceManagementRestrictionsEnabled = m_deviceManagementRestrictionsEnabled
        target.m_allLoadsBlockedByDeviceManagementRestrictionsForTesting = m_allLoadsBlockedByDeviceManagementRestrictionsForTesting
        target.m_boundInterfaceIdentifier = m_boundInterfaceIdentifier
        target.m_allowsCellularAccess = m_allowsCellularAccess
        target.m_legacyTLSEnabled = m_legacyTLSEnabled
        target.m_dataConnectionServiceType = m_dataConnectionServiceType
        target.m_ipAddressSpaceOverridesForTesting = m_ipAddressSpaceOverridesForTesting
        target.m_testingSessionEnabled = m_testingSessionEnabled
        target.m_testSpeedMultiplier = m_testSpeedMultiplier
        target.m_suppressesConnectionTerminationOnSystemChange = m_suppressesConnectionTerminationOnSystemChange
        target.m_allowsServerPreconnect = m_allowsServerPreconnect
        target.m_requiresSecureHTTPSProxyConnection = m_requiresSecureHTTPSProxyConnection
        target.m_shouldRunServiceWorkersOnMainThreadForTesting = m_shouldRunServiceWorkersOnMainThreadForTesting
        target.m_overrideServiceWorkerRegistrationCountTestingValue = m_overrideServiceWorkerRegistrationCountTestingValue
        target.m_preventsSystemHTTPProxyAuthentication = m_preventsSystemHTTPProxyAuthentication
        target.m_standaloneApplicationURL = m_standaloneApplicationURL
        target.m_enableInAppBrowserPrivacyForTesting = m_enableInAppBrowserPrivacyForTesting
        target.m_allowsHSTSWithUntrustedRootCertificate = m_allowsHSTSWithUntrustedRootCertificate
        target.m_qualifiedServerTrustDebugEnabledForTesting = m_qualifiedServerTrustDebugEnabledForTesting
        target.m_pcmMachServiceName = m_pcmMachServiceName
        target.m_webPushMachServiceName = m_webPushMachServiceName
        target.m_webPushPartitionString = m_webPushPartitionString
        target.m_trackingPreventionDebugModeEnabled = m_trackingPreventionDebugModeEnabled
        target.m_identifier = m_identifier
        #if WTF_PLATFORM_COCOA
        copyProxyConfiguration(target)
        #endif
        #if ENABLE_DECLARATIVE_WEB_PUSH
        target.m_isDeclarativeWebPushEnabled = m_isDeclarativeWebPushEnabled
        #endif
        target.m_additionalDomainsWithUserInteractionForTesting = m_additionalDomainsWithUserInteractionForTesting
        target.m_timeBasedEvictionMode = m_timeBasedEvictionMode
        target.m_timeBasedEvictionThreshold = m_timeBasedEvictionThreshold
        target.m_lastModificationTimeUpdateIntervalOverride = m_lastModificationTimeUpdateIntervalOverride
        target.m_timeBasedEvictionIntervalOverride = m_timeBasedEvictionIntervalOverride
        target.m_mockPushSubscriptionOriginsForTesting = m_mockPushSubscriptionOriginsForTesting
        target.m_defaultTrackingPreventionEnabledOverride = m_defaultTrackingPreventionEnabledOverride

        return copy
    }

    @cxx
    @implementation
    func webPushDaemonConnectionConfiguration() -> WebKit.WebPushD.WebPushDaemonConnectionConfiguration {
        var configuration = WebKit.WebPushD.WebPushDaemonConnectionConfiguration()
        configuration.pushPartitionString = m_webPushPartitionString
        configuration.dataStoreIdentifier = identifier()
        return configuration
    }
}
