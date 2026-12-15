// Copyright (C) 2019-2025 Apple Inc. All rights reserved.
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

private import CxxStdlib
import WebKit_Internal
import wtf

// C API entries declared by WKWebsiteDataStoreConfigurationRef.h, implemented with @c @implementation.
// FIXME: Move Create here with the retained-reference attribute the Copy getters use.

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationGetTypeID() -> WKTypeID {
    WebKit.toAPI(WebKit.WebsiteDataStoreConfiguration.APIType)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetNetworkCacheDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setNetworkCacheDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetIPAddressSpaceOverridesForTesting(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ overrides: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setIPAddressSpaceOverridesForTesting(consuming: WebKit.toWTFString(overrides!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetIndexedDBDatabaseDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setIndexedDBDatabaseDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetLocalStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setLocalStorageDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetWebSQLDatabaseDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setWebSQLDatabaseDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetCacheStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setCacheStorageDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetGeneralStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setGeneralStorageDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetMediaKeysStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setMediaKeysStorageDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetResourceLoadStatisticsDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setResourceLoadStatisticsDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetServiceWorkerRegistrationDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setServiceWorkerRegistrationDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetIsolatedSitesDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setIsolatedSitesDirectory(consuming: WebKit.toWTFString(directory!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetCookieStorageFile(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ cookieStorageFile: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setCookieStorageFile(consuming: WebKit.toWTFString(cookieStorageFile!))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetPCMMachServiceName(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ name: WKStringRef?
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!)
        .setPCMMachServiceName(consuming: name.map { WebKit.toWTFString($0) } ?? WTF.String())
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetResourceMonitorThrottlerDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ directory: WKStringRef?
) {
    #if ENABLE_CONTENT_EXTENSIONS
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setResourceMonitorThrottlerDirectory(consuming: WebKit.toWTFString(directory!))
    #endif
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationGetPerOriginStorageQuota(_ configuration: WKWebsiteDataStoreConfigurationRef?) -> UInt64 {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).perOriginStorageQuota()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetPerOriginStorageQuota(_ configuration: WKWebsiteDataStoreConfigurationRef?, _ quota: UInt64) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setPerOriginStorageQuota(quota)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationGetNetworkCacheSpeculativeValidationEnabled(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> Bool {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).networkCacheSpeculativeValidationEnabled()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetNetworkCacheSpeculativeValidationEnabled(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ enabled: Bool
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setNetworkCacheSpeculativeValidationEnabled(enabled)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationGetTestingSessionEnabled(_ configuration: WKWebsiteDataStoreConfigurationRef?) -> Bool {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).testingSessionEnabled()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetTestingSessionEnabled(_ configuration: WKWebsiteDataStoreConfigurationRef?, _ enabled: Bool) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setTestingSessionEnabled(enabled)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationGetStaleWhileRevalidateEnabled(_ configuration: WKWebsiteDataStoreConfigurationRef?) -> Bool {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).staleWhileRevalidateEnabled()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetStaleWhileRevalidateEnabled(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ enabled: Bool
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setStaleWhileRevalidateEnabled(enabled)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationHasOriginQuotaRatio(_ configuration: WKWebsiteDataStoreConfigurationRef?) -> Bool {
    Optional(fromCxx: WebKit.toWebsiteDataStoreConfiguration(configuration!).originQuotaRatio()) != nil
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetOriginQuotaRatio(_ configuration: WKWebsiteDataStoreConfigurationRef?, _ ratio: Double) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setOriginQuotaRatio(.init(ratio))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationClearOriginQuotaRatio(_ configuration: WKWebsiteDataStoreConfigurationRef?) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setOriginQuotaRatio(nil)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationHasTotalQuotaRatio(_ configuration: WKWebsiteDataStoreConfigurationRef?) -> Bool {
    Optional(fromCxx: WebKit.toWebsiteDataStoreConfiguration(configuration!).totalQuotaRatio()) != nil
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationClearTotalQuotaRatio(_ configuration: WKWebsiteDataStoreConfigurationRef?) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setTotalQuotaRatio(nil)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationOverridePersistentNotificationMinimumLifetimeForTesting(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> UInt32 {
    Optional(fromCxx: WebKit.toWebsiteDataStoreConfiguration(configuration!).overridePersistentNotificationMinimumLifetimeForTesting()) ?? 0
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationSetOverridePersistentNotificationMinimumLifetimeForTesting(
    _ configuration: WKWebsiteDataStoreConfigurationRef?,
    _ lifetime: UInt32
) {
    WebKit.toWebsiteDataStoreConfiguration(configuration!).setOverridePersistentNotificationMinimumLifetimeForTesting(lifetime)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyNetworkCacheDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.NetworkCacheDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyIndexedDBDatabaseDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.IndexedDBDatabaseDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyLocalStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.LocalStorageDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyWebSQLDatabaseDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.WebSQLDatabaseDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyCacheStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.CacheStorageDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyGeneralStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.GeneralStorageDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyMediaKeysStorageDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.MediaKeysStorageDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyResourceLoadStatisticsDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.ResourceLoadStatisticsDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyServiceWorkerRegistrationDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.ServiceWorkerRegistrationDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyIsolatedSitesDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.IsolatedSitesDirectory])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyCookieStorageFile(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.CookieStorageFile])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyPCMMachServiceName(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.PcmMachServiceName])
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreConfigurationCopyResourceMonitorThrottlerDirectory(
    _ configuration: WKWebsiteDataStoreConfigurationRef?
) -> WKStringRef? {
    #if ENABLE_CONTENT_EXTENSIONS
    WebKit.toCopiedAPI(WebKit.toWebsiteDataStoreConfiguration(configuration!)[.ResourceMonitorThrottlerDirectory])
    #else
    nil
    #endif
}
