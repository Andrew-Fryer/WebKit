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

import WebKit_Internal
import wtf

// The C API's website data store functions that moved to Swift. Each is declared by
// WKWebsiteDataStoreRef.h and implemented here with `@c @implementation`, so C clients link as before.
//
// The C API's names are fixed by its header (the exports keep them, so not lowerCamelCase, and the header documents them), and a
// C entry takes a nullable ref that the C++ dereferenced without a check, as every `toImpl` caller does.
// Each entry says so with a swift-format-ignore line.

// Every entry is nonisolated and runs on its C caller's thread, the main run loop.

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreGetTypeID() -> WKTypeID {
    WebKit.toAPI(WebKit.WebsiteDataStore.APIType)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreTerminateNetworkProcess(_ dataStore: WKWebsiteDataStoreRef?) {
    WebKit.toWebsiteDataStore(dataStore!).terminateNetworkProcess()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetServiceWorkerFetchTimeoutForTesting(_ dataStore: WKWebsiteDataStoreRef?, _ seconds: Double) {
    WebKit.toWebsiteDataStore(dataStore!).setServiceWorkerTimeoutForTesting(WTF.Seconds(seconds))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreResetServiceWorkerFetchTimeoutForTesting(_ dataStore: WKWebsiteDataStoreRef?) {
    WebKit.toWebsiteDataStore(dataStore!).resetServiceWorkerTimeoutForTesting()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreClearCrossOriginPreflightResultCacheForTesting(_ dataStore: WKWebsiteDataStoreRef?) {
    WebKit.toWebsiteDataStore(dataStore!).clearCrossOriginPreflightResultCacheForTesting()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetResourceLoadStatisticsEnabled(_ dataStore: WKWebsiteDataStoreRef?, _ enable: Bool) {
    WebKit.toWebsiteDataStore(dataStore!).setTrackingPreventionEnabled(enable)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreGetResourceLoadStatisticsEnabled(_ dataStore: WKWebsiteDataStoreRef?) -> Bool {
    WebKit.toWebsiteDataStore(dataStore!).trackingPreventionEnabled()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetResourceLoadStatisticsDebugMode(_ dataStore: WKWebsiteDataStoreRef?, _ enable: Bool) {
    WebKit.toWebsiteDataStore(dataStore!).setResourceLoadStatisticsDebugMode(enable)
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetCacheModelSynchronouslyForTesting(_ dataStore: WKWebsiteDataStoreRef?, _ cacheModel: WKCacheModel) {
    WebKit.toWebsiteDataStore(dataStore!).setCacheModelSynchronouslyForTesting(WebKit.toCacheModel(cacheModel))
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsShouldClassifyResourcesBeforeDataRecordsRemoval(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ value: Bool
) {
    WebKit.toWebsiteDataStore(dataStore!).setShouldClassifyResourcesBeforeDataRecordsRemoval(value: value) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsMinimumTimeBetweenDataRecordsRemoval(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ seconds: Double
) {
    WebKit.toWebsiteDataStore(dataStore!).setMinimumTimeBetweenDataRecordsRemoval(seconds: seconds) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsGrandfatheringTime(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ seconds: Double
) {
    WebKit.toWebsiteDataStore(dataStore!).setGrandfatheringTime(seconds: seconds) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsMaxStatisticsEntries(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ entries: UInt32
) {
    WebKit.toWebsiteDataStore(dataStore!).setMaxStatisticsEntries(maximumEntryCount: Int(entries)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsPruneEntriesDownTo(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ entries: UInt32
) {
    WebKit.toWebsiteDataStore(dataStore!).setPruneEntriesDownTo(pruneTargetCount: Int(entries)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsGrandfathered(_ dataStore: WKWebsiteDataStoreRef?, _ host: WKStringRef?, _ value: Bool) {
    WebKit.toWebsiteDataStore(dataStore!).setGrandfathered(url: WebKit.toURL(host!), isGrandfathered: value) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsSubframeUnderTopFrameOrigin(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ host: WKStringRef?,
    _ topFrameHost: WKStringRef?
) {
    WebKit.toWebsiteDataStore(dataStore!)
        .setSubframeUnderTopFrameDomain(subframe: WebKit.toURL(host!), topFrame: WebKit.toURL(topFrameHost!)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsSubresourceUnderTopFrameOrigin(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ host: WKStringRef?,
    _ topFrameHost: WKStringRef?
) {
    WebKit.toWebsiteDataStore(dataStore!)
        .setSubresourceUnderTopFrameDomain(subresource: WebKit.toURL(host!), topFrame: WebKit.toURL(topFrameHost!)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsSubresourceUniqueRedirectTo(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ host: WKStringRef?,
    _ hostRedirectedTo: WKStringRef?
) {
    WebKit.toWebsiteDataStore(dataStore!)
        .setSubresourceUniqueRedirectTo(subresource: WebKit.toURL(host!), redirectedTo: WebKit.toURL(hostRedirectedTo!)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsSubresourceUniqueRedirectFrom(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ host: WKStringRef?,
    _ hostRedirectedFrom: WKStringRef?
) {
    WebKit.toWebsiteDataStore(dataStore!)
        .setSubresourceUniqueRedirectFrom(subresource: WebKit.toURL(host!), redirectedFrom: WebKit.toURL(hostRedirectedFrom!)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsTopFrameUniqueRedirectTo(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ host: WKStringRef?,
    _ hostRedirectedTo: WKStringRef?
) {
    WebKit.toWebsiteDataStore(dataStore!)
        .setTopFrameUniqueRedirectTo(topFrame: WebKit.toURL(host!), redirectedTo: WebKit.toURL(hostRedirectedTo!)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetStatisticsTopFrameUniqueRedirectFrom(
    _ dataStore: WKWebsiteDataStoreRef?,
    _ host: WKStringRef?,
    _ hostRedirectedFrom: WKStringRef?
) {
    WebKit.toWebsiteDataStore(dataStore!)
        .setTopFrameUniqueRedirectFrom(topFrame: WebKit.toURL(host!), redirectedFrom: WebKit.toURL(hostRedirectedFrom!)) {}
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreGetNetworkProcessIdentifier(_ dataStore: WKWebsiteDataStoreRef?) -> WKProcessID {
    WebKit.toWebsiteDataStore(dataStore!).networkProcessForSwift().ptr().processID()
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetAllowsAnySSLCertificateForWebSocketTesting(_ dataStore: WKWebsiteDataStoreRef?, _ allows: Bool) {
}

// swift-format-ignore: AlwaysUseLowerCamelCase, AllPublicDeclarationsHaveDocumentation, NeverForceUnwrap
@c
@implementation
public func WKWebsiteDataStoreSetPerOriginStorageQuota(_ dataStore: WKWebsiteDataStoreRef?, _ quota: UInt64) {
}
