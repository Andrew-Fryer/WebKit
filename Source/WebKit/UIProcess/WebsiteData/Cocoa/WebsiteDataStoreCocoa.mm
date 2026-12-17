/*
 * Copyright (C) 2015-2025 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#import "config.h"
#import "WebsiteDataStore.h"

#import "CookieStorageUtilsCF.h"
#import "DefaultWebBrowserChecks.h"
#import "LegacyGlobalSettings.h"
#import "NetworkProcessMessages.h"
#import "NetworkProcessProxy.h"
#import "SandboxUtilities.h"
#import "UnifiedOriginStorageLevel.h"
#import "WebFramePolicyListenerProxy.h"
#import "WebKit-Swift.h"
#import "WebPageProxy.h"
#import "WebPreferencesDefaultValues.h"
#import "WebPreferencesKeys.h"
#import "WebProcessProxy.h"
#import "WebResourceLoadStatisticsStore.h"
#import "WebsiteDataStoreParameters.h"
#import <WebCore/RegistrableDomain.h>
#import <WebCore/SearchPopupMenuCocoa.h>
#import <WebCore/SecurityOriginData.h>
#import <WebCore/ThirdPartyCookieBlockingMode.h>
#import <WebCore/TrackingPreventionTypes.h>
#import <pal/spi/cf/CFNetworkSPI.h>
#import <pal/spi/cocoa/NetworkSPI.h>
#import <wtf/FileSystem.h>
#import <wtf/NeverDestroyed.h>
#import <wtf/ProcessPrivilege.h>
#import <wtf/URL.h>
#import <wtf/UUID.h>
#import <wtf/cocoa/Entitlements.h>
#import <wtf/cocoa/RuntimeApplicationChecksCocoa.h>
#import <wtf/text/MakeString.h>
#import <wtf/text/cf/StringConcatenateCF.h>
#import <NetworkProcess/cocoa/NetworkSoftLink.h>

#if ENABLE(GPU_PROCESS)
#import "GPUProcessProxy.h"
#endif

#if ENABLE(SCREEN_TIME)
#import <pal/cocoa/ScreenTimeSoftLink.h>
#endif

#if PLATFORM(IOS_FAMILY)
#import <UIKit/UIApplication.h>
#import <pal/ios/ManagedConfigurationSoftLink.h>
#import <pal/spi/ios/ManagedConfigurationSPI.h>
#endif

namespace WebKit {

#if ENABLE(APP_BOUND_DOMAINS)
static WorkQueue& appBoundDomainQueue()
{
    static NeverDestroyed<Ref<WorkQueue>> queue = WorkQueue::create("com.apple.WebKit.AppBoundDomains"_s);
    return queue.get();
}
static std::atomic<bool> hasInitializedAppBoundDomains = false;
static std::atomic<bool> keyExists = false;
#endif

#if ENABLE(MANAGED_DOMAINS)
static WorkQueue& managedDomainQueueSingleton()
{
    static MainRunLoopNeverDestroyed<Ref<WorkQueue>> queue = WorkQueue::create("com.apple.WebKit.ManagedDomains"_s);
    return queue.get();
}
static std::atomic<bool> hasInitializedManagedDomains = false;
static std::atomic<bool> managedKeyExists = false;
#endif

void WebsiteDataStore::platformSetNetworkParameters(WebsiteDataStoreParameters& parameters)
{
    ASSERT(hasProcessPrivilege(ProcessPrivilege::CanAccessRawCookies));

    RetainPtr defaults = [NSUserDefaults standardUserDefaults];
    WebCore::RegistrableDomain resourceLoadStatisticsManualPrevalentResource { };
    if (RetainPtr manualPrevalentResource = [defaults stringForKey:@"ITPManualPrevalentResource"]) {
        URL url { { }, manualPrevalentResource.get() };
        if (!url.isValid())
            url = { { }, makeString("http://"_s, manualPrevalentResource.get()) };
        if (url.isValid())
            resourceLoadStatisticsManualPrevalentResource = WebCore::RegistrableDomain { url };
    }

    URL httpProxy = m_configuration->httpProxy();
    URL httpsProxy = m_configuration->httpsProxy();

    bool isSafari = false;
    bool isMiniBrowser = false;
#if PLATFORM(IOS_FAMILY)
    isSafari = WTF::IOSApplication::isMobileSafari();
    isMiniBrowser = WTF::IOSApplication::isMiniBrowser();
#elif PLATFORM(MAC)
    isSafari = WTF::MacApplication::isSafari();
    isMiniBrowser = WTF::MacApplication::isMiniBrowser();
#endif
    // FIXME: Remove these once Safari adopts _WKWebsiteDataStoreConfiguration.httpProxy and .httpsProxy.
    if (!httpProxy.isValid() && (isSafari || isMiniBrowser))
        httpProxy = URL { [defaults stringForKey:@"WebKit2HTTPProxy"] };
    if (!httpsProxy.isValid() && (isSafari || isMiniBrowser))
        httpsProxy = URL { [defaults stringForKey:@"WebKit2HTTPSProxy"] };

    setNetworkParametersFromDefaults(parameters, isSafari);
    parameters.networkSessionParameters.httpProxy = WTF::move(httpProxy);
    parameters.networkSessionParameters.httpsProxy = WTF::move(httpsProxy);
    parameters.networkSessionParameters.resourceLoadStatisticsParameters.manualPrevalentResource = WTF::move(resourceLoadStatisticsManualPrevalentResource);

    auto& directories = resolvedDirectories();
#if HAVE(ALTERNATIVE_SERVICE)
    SandboxExtension::Handle alternativeServiceStorageDirectoryExtensionHandle;
    String alternativeServiceStorageDirectory = directories.alternativeServicesDirectory;
    createHandleFromResolvedPathIfPossible(alternativeServiceStorageDirectory, alternativeServiceStorageDirectoryExtensionHandle);
#endif

    parameters.networkSessionParameters.proxyConfiguration = configuration().proxyConfiguration();
    parameters.networkSessionParameters.sourceApplicationBundleIdentifier = configuration().sourceApplicationBundleIdentifier();
    parameters.networkSessionParameters.sourceApplicationSecondaryIdentifier = configuration().sourceApplicationSecondaryIdentifier();
#if HAVE(ALTERNATIVE_SERVICE)
    parameters.networkSessionParameters.alternativeServiceDirectory = WTF::move(alternativeServiceStorageDirectory);
    parameters.networkSessionParameters.alternativeServiceDirectoryExtensionHandle = WTF::move(alternativeServiceStorageDirectoryExtensionHandle);
#endif
    parameters.networkSessionParameters.resourceLoadStatisticsParameters.standaloneApplicationDomain = WebCore::RegistrableDomain { m_configuration->standaloneApplicationURL() };

    auto cookieFile = directories.cookieStorageFile;
#if PLATFORM(MAC)
    if (cookieFile.isEmpty())
        parameters.cookieStoragePath = FileSystem::parentPath(defaultCookieStorageFile(libraryRootDirectory()));
    else
        parameters.cookieStoragePath = FileSystem::parentPath(cookieFile);
#else
    parameters.cookieStoragePath = resolvedCookieStorageDirectory();
#endif

    createHandleFromResolvedPathIfPossible(FileSystem::parentPath(cookieFile), parameters.cookieStoragePathExtensionHandle);

    if (m_uiProcessCookieStorageIdentifier.isEmpty()) {
        auto utf8File = makeUTF8CString(cookieFile);
        RetainPtr url = adoptCF(CFURLCreateFromFileSystemRepresentation(kCFAllocatorDefault, byteCast<UInt8>(utf8File.span()).data(), static_cast<CFIndex>(utf8File.length()), true));
        RetainPtr cfCookieStorage = adoptCF(CFHTTPCookieStorageCreateFromFile(kCFAllocatorDefault, url.get(), nullptr));
        m_uiProcessCookieStorageIdentifier = identifyingDataFromCookieStorage(cfCookieStorage.get());
    }

    parameters.uiProcessCookieStorageIdentifier = m_uiProcessCookieStorageIdentifier;
}

void WebsiteDataStore::platformInitialize()
{
#if ENABLE(APP_BOUND_DOMAINS)
    initializeAppBoundDomains();
#endif
#if ENABLE(MANAGED_DOMAINS)
    initializeManagedDomains();
#endif
}

void WebsiteDataStore::platformDestroy()
{
}

void WebsiteDataStore::fetchAllDataStoreIdentifiers(CompletionHandler<void(Vector<WTF::UUID>&&)>&& completionHandler)
{
    ASSERT(isMainRunLoop());

    websiteDataStoreIOQueueSingleton().dispatch([completionHandler = WTF::move(completionHandler), directory = defaultWebsiteDataStoreRootDirectory().isolatedCopy()]() mutable {
        auto identifiers = WTF::compactMap(FileSystem::listDirectory(directory), [](auto&& identifierString) {
            return WTF::UUID::parse(identifierString);
        });
        RunLoop::mainSingleton().dispatch([completionHandler = WTF::move(completionHandler), identifiers = crossThreadCopy(WTF::move(identifiers))]() mutable {
            completionHandler(WTF::move(identifiers));
        });
    });
}

void WebsiteDataStore::removeDataStoreWithIdentifierImpl(const WTF::UUID& identifier, CompletionHandler<void(const String&)>&& completionHandler)
{
    websiteDataStoreIOQueueSingleton().dispatch([completionHandler = WTF::move(completionHandler), identifier, directory = defaultWebsiteDataStoreDirectory(identifier).isolatedCopy()]() mutable {
        RetainPtr nsCredentialStorage = adoptNS([[NSURLCredentialStorage alloc] _initWithIdentifier:identifier.toString().createNSString().get() private:NO]);
        RetainPtr credentials = [nsCredentialStorage allCredentials];
        for (NSURLProtectionSpace *space in credentials.get()) {
            for (NSURLCredential *credential in [credentials.get()[space] allValues])
                [nsCredentialStorage removeCredential:credential forProtectionSpace:space];
        }

        bool deleted = FileSystem::deleteNonEmptyDirectory(directory);
        RunLoop::mainSingleton().dispatch([completionHandler = WTF::move(completionHandler), deleted]() mutable {
            if (!deleted)
                return completionHandler("Failed to delete files on disk"_s);

            completionHandler({ });
        });
    });
}

void WebsiteDataStore::removeDataStoreWithIdentifier(const WTF::UUID& identifier, CompletionHandler<void(const String&)>&& callback)
{
    ASSERT(isMainRunLoop());

    auto completionHandler = [identifier, callback = WTF::move(callback)](const String& error) mutable {
        RELEASE_LOG(Storage, "WebsiteDataStore::removeDataStoreWithIdentifier: Removal completed for identifier %" PUBLIC_LOG_STRING " (error '%" PUBLIC_LOG_STRING "')", makeUTF8CString(identifier.toString()), error.isEmpty() ? "null"_s : makeUTF8CString(error));
        callback(error);
    };
    RELEASE_LOG(Storage, "WebsiteDataStore::removeDataStoreWithIdentifier: Removal started for identifier %" PUBLIC_LOG_STRING, makeUTF8CString(identifier.toString()));
    if (!identifier.isValid())
        return completionHandler("Identifier is invalid"_s);

    if (RefPtr existingDataStore = existingDataStoreForIdentifier(identifier)) {
        if (existingDataStore->hasActivePages())
            return completionHandler("Data store is in use"_s);

        // FIXME: Try removing session from network process instead of returning error.
        if (existingDataStore->networkProcessIfExists())
            return completionHandler("Data store is in use (by network process)"_s);
    }

    if (RefPtr networkProcess = NetworkProcessProxy::defaultNetworkProcess().get()) {
        networkProcess->sendWithAsyncReply(Messages::NetworkProcess::EnsureSessionWithDataStoreIdentifierRemoved { identifier }, [identifier, completionHandler = WTF::move(completionHandler)]() mutable {
            removeDataStoreWithIdentifierImpl(identifier, WTF::move(completionHandler));
        });
        return;
    }

    removeDataStoreWithIdentifierImpl(identifier, WTF::move(completionHandler));
}

String WebsiteDataStore::defaultWebsiteDataStoreDirectory(const WTF::UUID& identifier)
{
    return FileSystem::pathByAppendingComponent(defaultWebsiteDataStoreRootDirectory(), identifier.toString());
}

String WebsiteDataStore::thirdPartyCookieBlockingDisabledKey()
{
    return WebPreferencesKey::isThirdPartyCookieBlockingDisabledKey();
}

#if ENABLE(APP_BOUND_DOMAINS)
static HashSet<WebCore::RegistrableDomain>& appBoundDomains()
{
    RELEASE_ASSERT(RunLoop::isMain());
    static NeverDestroyed<HashSet<WebCore::RegistrableDomain>> appBoundDomains;
    return appBoundDomains;
}

static HashSet<String>& appBoundSchemes()
{
    RELEASE_ASSERT(RunLoop::isMain());
    static NeverDestroyed<HashSet<String>> appBoundSchemes;
    return appBoundSchemes;
}

void WebsiteDataStore::initializeAppBoundDomains(ForceReinitialization forceReinitialization)
{
    ASSERT(RunLoop::isMain());

    if (hasInitializedAppBoundDomains && forceReinitialization != ForceReinitialization::Yes)
        return;
    
    static const auto maxAppBoundDomainCount = 10;

    protect(appBoundDomainQueue())->dispatch([forceReinitialization] () mutable {
        if (hasInitializedAppBoundDomains && forceReinitialization != ForceReinitialization::Yes)
            return;
        
        NSArray<NSString *> *appBoundData = [[NSBundle mainBundle] objectForInfoDictionaryKey:@"WKAppBoundDomains"];
        keyExists = !!appBoundData;
        
        RunLoop::mainSingleton().dispatch([forceReinitialization, appBoundData = retainPtr(appBoundData)] {
            if (hasInitializedAppBoundDomains && forceReinitialization != ForceReinitialization::Yes)
                return;

            if (forceReinitialization == ForceReinitialization::Yes)
                appBoundDomains().clear();

            for (NSString *data in appBoundData.get()) {
                if (appBoundDomains().size() + appBoundSchemes().size() >= maxAppBoundDomainCount)
                    break;
                if ([data hasSuffix:@":"]) {
                    auto appBoundScheme = String([data substringToIndex:[data length] - 1]);
                    if (!appBoundScheme.isEmpty()) {
                        appBoundSchemes().add(appBoundScheme);
                        continue;
                    }
                }

                URL url { data };
                if (url.protocol().isEmpty())
                    url.setProtocol("https"_s);
                if (!url.isValid())
                    continue;
                WebCore::RegistrableDomain appBoundDomain { url };
                if (appBoundDomain.isEmpty())
                    continue;
                appBoundDomains().add(appBoundDomain);
            }
            hasInitializedAppBoundDomains = true;
            if (isAppBoundITPRelaxationEnabled)
                forwardAppBoundDomainsToITPIfInitialized([] { });
        });
    });
}

void WebsiteDataStore::addTestDomains() const
{
    if (appBoundDomains().isEmpty()) {
        for (auto& domain : appBoundDomainsForTesting(applicationBundleIdentifier()))
            appBoundDomains().add(domain);
    }
}

void WebsiteDataStore::ensureAppBoundDomains(CompletionHandler<void(const HashSet<WebCore::RegistrableDomain>&, const HashSet<String>&)>&& completionHandler) const
{
    if (hasInitializedAppBoundDomains) {
        if (m_configuration->enableInAppBrowserPrivacyForTesting())
            addTestDomains();
        completionHandler(appBoundDomains(), appBoundSchemes());
        return;
    }

    // Hopping to the background thread then back to the main thread
    // ensures that initializeAppBoundDomains() has finished.
    protect(appBoundDomainQueue())->dispatch([this, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler)] () mutable {
        RunLoop::mainSingleton().dispatch([this, protectedThis = WTF::move(protectedThis), completionHandler = WTF::move(completionHandler)] () mutable {
            ASSERT(hasInitializedAppBoundDomains);
            if (m_configuration->enableInAppBrowserPrivacyForTesting())
                addTestDomains();
            completionHandler(appBoundDomains(), appBoundSchemes());
        });
    });
}

static NavigatingToAppBoundDomain schemeOrDomainIsAppBound(const String& host, const String& protocol, const HashSet<WebCore::RegistrableDomain>& domains, const HashSet<String>& schemes)
{
    auto schemeIsAppBound = !protocol.isNull() && schemes.contains(protocol);
    auto domainIsAppBound = domains.contains(WebCore::RegistrableDomain::uncheckedCreateFromHost(host));
    return schemeIsAppBound || domainIsAppBound ? NavigatingToAppBoundDomain::Yes : NavigatingToAppBoundDomain::No;
}

void WebsiteDataStore::beginAppBoundDomainCheck(const String& host, const String& protocol, WebFramePolicyListenerProxy& listener)
{
    ASSERT(RunLoop::isMain());

    ensureAppBoundDomains([host, protocol, listener = Ref { listener }] (auto& domains, auto& schemes) mutable {
        // Must check for both an empty app bound domains list and an empty key before returning nullopt
        // because test cases may have app bound domains but no key.
        bool hasAppBoundDomains = keyExists || !domains.isEmpty();
        if (!hasAppBoundDomains) {
            listener->didReceiveAppBoundDomainResult(std::nullopt);
            return;
        }
        listener->didReceiveAppBoundDomainResult(schemeOrDomainIsAppBound(host, protocol, domains, schemes));
    });
}

void WebsiteDataStore::getAppBoundDomains(CompletionHandler<void(const HashSet<WebCore::RegistrableDomain>&)>&& completionHandler) const
{
    ASSERT(RunLoop::isMain());

    ensureAppBoundDomains([completionHandler = WTF::move(completionHandler)] (auto& domains, auto& schemes) mutable {
        completionHandler(domains);
    });
}

void WebsiteDataStore::getAppBoundSchemes(CompletionHandler<void(const HashSet<String>&)>&& completionHandler) const
{
    ASSERT(RunLoop::isMain());

    ensureAppBoundDomains([completionHandler = WTF::move(completionHandler)] (auto& domains, auto& schemes) mutable {
        completionHandler(schemes);
    });
}

std::optional<HashSet<WebCore::RegistrableDomain>> WebsiteDataStore::appBoundDomainsIfInitialized()
{
    ASSERT(RunLoop::isMain());
    if (!hasInitializedAppBoundDomains)
        return std::nullopt;
    return appBoundDomains();
}

void WebsiteDataStore::setAppBoundDomainsForTesting(HashSet<WebCore::RegistrableDomain>&& domains, CompletionHandler<void()>&& completionHandler)
{
    for (auto& domain : domains)
        RELEASE_ASSERT(domain == "localhost"_s || domain == "127.0.0.1"_s);

    appBoundDomains() = WTF::move(domains);
    hasInitializedAppBoundDomains = true;
    forwardAppBoundDomainsToITPIfInitialized(WTF::move(completionHandler));
}

void WebsiteDataStore::reinitializeAppBoundDomains()
{
    hasInitializedAppBoundDomains = false;
    initializeAppBoundDomains(ForceReinitialization::Yes);
}
#endif


#if ENABLE(MANAGED_DOMAINS)
NODELETE static HashSet<WebCore::RegistrableDomain>& managedDomains()
{
    RELEASE_ASSERT(RunLoop::isMain());
    static NeverDestroyed<HashSet<WebCore::RegistrableDomain>> managedDomains;
    return managedDomains;
}

#if PLATFORM(MAC)
static NSString *managedSitesIdentifierSingleton()
{
    static NSString *identifier = @"com.apple.mail-shared";
    return identifier;
}

static NSString *crossSiteTrackingPreventionRelaxedDomainsKeySingleton()
{
    static NSString *key = @"CrossSiteTrackingPreventionRelaxedDomains";
    return key;
}

static NSString *crossSiteTrackingPreventionRelaxedAppsKeySingleton()
{
    static NSString *key = @"CrossSiteTrackingPreventionRelaxedApps";
    return key;
}
#endif

void WebsiteDataStore::initializeManagedDomains(ForceReinitialization forceReinitialization)
{
    ASSERT(RunLoop::isMain());

    if (hasInitializedManagedDomains && forceReinitialization != ForceReinitialization::Yes)
        return;

    managedDomainQueueSingleton().dispatch([forceReinitialization] () mutable {
        if (hasInitializedManagedDomains && forceReinitialization != ForceReinitialization::Yes)
            return;
        static const auto maxManagedDomainCount = 10;
        RetainPtr<NSArray<NSString *>> crossSiteTrackingPreventionRelaxedDomains;
        RetainPtr<NSArray<NSString *>> crossSiteTrackingPreventionRelaxedApps;

        bool isSafari = false;
#if PLATFORM(MAC)
        isSafari = WTF::MacApplication::isSafari();
        RetainPtr path = [adoptNS([[NSString alloc] initWithFormat:@"/Library/Managed Preferences/%@/%@.plist", RetainPtr { NSUserName() }.get(), managedSitesIdentifierSingleton()]) stringByStandardizingPath];
        RetainPtr managedSitesPrefs = adoptNS([[NSDictionary alloc] initWithContentsOfFile:path.get()]);
        crossSiteTrackingPreventionRelaxedDomains = dynamic_objc_cast<NSArray>([managedSitesPrefs objectForKey:crossSiteTrackingPreventionRelaxedDomainsKeySingleton()]);
        crossSiteTrackingPreventionRelaxedApps = dynamic_objc_cast<NSArray>([managedSitesPrefs objectForKey:crossSiteTrackingPreventionRelaxedAppsKeySingleton()]);
#elif !PLATFORM(MACCATALYST)
        isSafari = WTF::IOSApplication::isMobileSafari();
        if ([PAL::getMCProfileConnectionClassSingleton() instancesRespondToSelector:@selector(crossSiteTrackingPreventionRelaxedDomains)])
            crossSiteTrackingPreventionRelaxedDomains = [(MCProfileConnection *)[PAL::getMCProfileConnectionClassSingleton() sharedConnection] crossSiteTrackingPreventionRelaxedDomains];
        else
            crossSiteTrackingPreventionRelaxedDomains = @[];

        auto relaxedAppsSelector = NSSelectorFromString(@"crossSiteTrackingPreventionRelaxedApps");
        if ([PAL::getMCProfileConnectionClassSingleton() instancesRespondToSelector:relaxedAppsSelector])
            crossSiteTrackingPreventionRelaxedApps = dynamic_objc_cast<NSArray>([[PAL::getMCProfileConnectionClassSingleton() sharedConnection] performSelector:relaxedAppsSelector]);
        else
            crossSiteTrackingPreventionRelaxedApps = @[];
#endif
        managedKeyExists = !!crossSiteTrackingPreventionRelaxedDomains;
    
        RetainPtr<NSString> bundleID = [[NSBundle mainBundle] bundleIdentifier];
        bool shouldUseRelaxedDomainsIfAvailable = isSafari || isRunningTest(bundleID.get()) || [crossSiteTrackingPreventionRelaxedApps containsObject:bundleID.get()];
        if (!shouldUseRelaxedDomainsIfAvailable)
            return;

        RunLoop::mainSingleton().dispatch([forceReinitialization, crossSiteTrackingPreventionRelaxedDomains] {
            if (hasInitializedManagedDomains && forceReinitialization != ForceReinitialization::Yes)
                return;

            if (forceReinitialization == ForceReinitialization::Yes)
                managedDomains().clear();

            for (NSString *data in crossSiteTrackingPreventionRelaxedDomains.get()) {
                if (managedDomains().size() >= maxManagedDomainCount)
                    break;

                URL url { data };
                if (url.protocol().isEmpty())
                    url.setProtocol("https"_s);
                if (!url.isValid())
                    continue;
                WebCore::RegistrableDomain managedDomain { url };
                if (managedDomain.isEmpty())
                    continue;
                managedDomains().add(managedDomain);
            }
            hasInitializedManagedDomains = true;
            forwardManagedDomainsToITPIfInitialized([] { });
        });
    });
}

void WebsiteDataStore::ensureManagedDomains(CompletionHandler<void(const HashSet<WebCore::RegistrableDomain>&)>&& completionHandler) const
{
    if (hasInitializedManagedDomains) {
        completionHandler(managedDomains());
        return;
    }

    // Hopping to the background thread then back to the main thread
    // ensures that initializeManagedDomains() has finished.
    managedDomainQueueSingleton().dispatch([protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler)] () mutable {
        RunLoop::mainSingleton().dispatch([protectedThis = WTF::move(protectedThis), completionHandler = WTF::move(completionHandler)] () mutable {
            ASSERT(hasInitializedManagedDomains);
            completionHandler(managedDomains());
        });
    });
}

void WebsiteDataStore::getManagedDomains(CompletionHandler<void(const HashSet<WebCore::RegistrableDomain>&)>&& completionHandler) const
{
    ASSERT(RunLoop::isMain());

    ensureManagedDomains([completionHandler = WTF::move(completionHandler)] (auto& domains) mutable {
        completionHandler(domains);
    });
}

const HashSet<WebCore::RegistrableDomain>* WebsiteDataStore::managedDomainsIfInitialized()
{
    ASSERT(RunLoop::isMain());
    if (!hasInitializedManagedDomains)
        return nullptr;
    return &managedDomains();
}

void WebsiteDataStore::setManagedDomainsForTesting(HashSet<WebCore::RegistrableDomain>&& domains, CompletionHandler<void()>&& completionHandler)
{
    for (auto& domain : domains)
        RELEASE_ASSERT(domain == "localhost"_s || domain == "127.0.0.1"_s);

    managedDomains() = WTF::move(domains);
    hasInitializedManagedDomains = true;
    forwardManagedDomainsToITPIfInitialized(WTF::move(completionHandler));
}

void WebsiteDataStore::reinitializeManagedDomains()
{
    hasInitializedManagedDomains = false;
    initializeManagedDomains(ForceReinitialization::Yes);
}
#endif

bool WebsiteDataStore::networkProcessHasEntitlementForTesting(String entitlement)
{
    return WTF::hasEntitlement(protect(protect(networkProcess().connection())->xpcConnection()).get(), entitlement);
}

// FIXME: (rdar://192728798) A Swift implementation of a function returning std::optional<double> leaves the engaged flag unwritten.
std::optional<double> WebsiteDataStore::defaultOriginQuotaRatio()
{
    return defaultOriginQuotaRatioValue();
}

// FIXME: (rdar://192728798) A Swift implementation of a function returning std::optional<double> leaves the engaged flag unwritten.
std::optional<double> WebsiteDataStore::defaultTotalQuotaRatio()
{
    return defaultTotalQuotaRatioValue();
}

#if PLATFORM(IOS_FAMILY)

String WebsiteDataStore::cacheDirectoryInContainerOrHomeDirectory(String subpath)
{
    String path = pathForProcessContainer();
    if (path.isEmpty())
        path = NSHomeDirectory();

    return makeString(path, subpath);
}

String WebsiteDataStore::parentBundleDirectory() const
{
    if (!isPersistent())
        return emptyString();

    return [[[NSBundle mainBundle] bundlePath] stringByStandardizingPath];
}

String WebsiteDataStore::resolvedCookieStorageDirectory()
{
    if (m_resolvedCookieStorageDirectory.isNull()) {
        if (!isPersistent())
            m_resolvedCookieStorageDirectory = emptyString();
        else {
            auto directory = cacheDirectoryInContainerOrHomeDirectory("/Library/Cookies"_s);
            m_resolvedCookieStorageDirectory = resolveAndCreateReadWriteDirectoryForSandboxExtension(directory);
        }
    }

    return m_resolvedCookieStorageDirectory;
}

String WebsiteDataStore::resolvedContainerCachesNetworkingDirectory()
{
    if (m_resolvedContainerCachesNetworkingDirectory.isNull()) {
        if (!isPersistent())
            m_resolvedContainerCachesNetworkingDirectory = emptyString();
        else {
            auto directory = cacheDirectoryInContainerOrHomeDirectory("/Library/Caches/com.apple.WebKit.Networking/"_s);
            m_resolvedContainerCachesNetworkingDirectory = resolveAndCreateReadWriteDirectoryForSandboxExtension(directory);
        }
    }

    return m_resolvedContainerCachesNetworkingDirectory;
}

String WebsiteDataStore::resolvedContainerTemporaryDirectory()
{
    if (m_resolvedContainerTemporaryDirectory.isNull())
        m_resolvedContainerTemporaryDirectory = defaultResolvedContainerTemporaryDirectory();

    return m_resolvedContainerTemporaryDirectory;
}

String WebsiteDataStore::defaultResolvedContainerTemporaryDirectory()
{
    static NeverDestroyed<String> resolvedTemporaryDirectory = resolveAndCreateReadWriteDirectoryForSandboxExtension(String(NSTemporaryDirectory()));
    return resolvedTemporaryDirectory;
}

void WebsiteDataStore::setBackupExclusionPeriodForTesting(Seconds period, CompletionHandler<void()>&& completionHandler)
{
    protect(networkProcess())->setBackupExclusionPeriodForTesting(m_sessionID, period, WTF::move(completionHandler));
}

#endif

void WebsiteDataStore::saveRecentSearches(const String& name, const Vector<WebCore::RecentSearch>& searchItems)
{
    m_queue->dispatch([name = name.isolatedCopy(), searchItems = crossThreadCopy(searchItems), directory = resolvedDirectories().searchFieldHistoryDirectory.isolatedCopy()] {
        WebCore::saveRecentSearchesToFile(name, searchItems, directory);
    });
}

void WebsiteDataStore::loadRecentSearches(const String& name, CompletionHandler<void(Vector<WebCore::RecentSearch>&&)>&& completionHandler)
{
    m_queue->dispatch([name = name.isolatedCopy(), completionHandler = WTF::move(completionHandler), directory = resolvedDirectories().searchFieldHistoryDirectory.isolatedCopy()]() mutable {
        auto result = WebCore::loadRecentSearchesFromFile(name, directory);
        RunLoop::mainSingleton().dispatch([completionHandler = WTF::move(completionHandler), result = crossThreadCopy(result)]() mutable {
            completionHandler(WTF::move(result));
        });
    });
}

void WebsiteDataStore::removeRecentSearches(WallTime oldestTimeToRemove, CompletionHandler<void()>&& completionHandler)
{
    m_queue->dispatch([time = oldestTimeToRemove.isolatedCopy(), directory = resolvedDirectories().searchFieldHistoryDirectory.isolatedCopy(), completionHandler = WTF::move(completionHandler)]() mutable {
        WebCore::removeRecentlyModifiedRecentSearchesFromFile(time, directory);
        RunLoop::mainSingleton().dispatch(WTF::move(completionHandler));
    });
}

EnhancedSecuritySitesHolder& WebsiteDataStore::enhancedSecuritySitesHolder() LIFETIME_BOUND
{
    ASSERT(isPersistent());

    if (!m_enhancedSecuritySites)
        lazyInitialize(m_enhancedSecuritySites, makeUniqueWithoutFastMallocCheck<EnhancedSecuritySitesHolder>(EnhancedSecuritySitesHolder::init(resolvedDirectories().enhancedSecurityDirectory)));

    return *m_enhancedSecuritySites;
}

void WebsiteDataStore::trackEnhancedSecurityForDomain(WebCore::RegistrableDomain&& domain, EnhancedSecurity reason)
{
    if (!isPersistent())
        return;

    enhancedSecuritySitesHolder().trackEnhancedSecurityForDomain(WTF::move(domain), reason);
}

void WebsiteDataStore::fetchEnhancedSecurityOnlyDomains(CompletionHandler<void(HashSet<WebCore::RegistrableDomain>&&)>&& completionHandler)
{
    if (!isPersistent())
        return completionHandler({ });

    enhancedSecuritySitesHolder().fetchEnhancedSecurityOnlyDomains(RegistrableDomainSetHandlerBox::create(WTF::move(completionHandler)).ptr());
}

void WebsiteDataStore::fetchAllEnhancedSecuritySites(CompletionHandler<void(HashSet<WebCore::RegistrableDomain>&&)>&& completionHandler)
{
    if (!isPersistent())
        return completionHandler({ });

    enhancedSecuritySitesHolder().fetchAllEnhancedSecuritySites(RegistrableDomainSetHandlerBox::create(WTF::move(completionHandler)).ptr());
}

void WebsiteDataStore::removeEnhancedSecuritySites(const Vector<WebCore::SecurityOriginData>& origins, CompletionHandler<void()>&& completionHandler)
{
    if (!isPersistent())
        return completionHandler();

    auto sites = origins.map([](auto& origin) {
        return WebCore::RegistrableDomain { origin };
    });

    enhancedSecuritySitesHolder().deleteSites(WTF::move(sites), VoidHandlerBox::create(WTF::move(completionHandler)).ptr());
}

void WebsiteDataStore::removeAllEnhancedSecuritySites(CompletionHandler<void()>&& completionHandler)
{
    if (!isPersistent())
        return completionHandler();

    enhancedSecuritySitesHolder().deleteAllSites(VoidHandlerBox::create(WTF::move(completionHandler)).ptr());
}

}
