/*
 * Copyright (C) 2014-2019 Apple Inc. All rights reserved.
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
#import "WKWebsiteDataStoreInternal.h"

#import "APIString.h"
#import "AuthenticationChallengeDispositionCocoa.h"
#import "BackgroundFetchChange.h"
#import "BackgroundFetchState.h"
#import "BaseBoardSPI.h"
#import "CompletionHandlerCallChecker.h"
#import "NetworkProcessProxy.h"
#import "SecurityFlagsController.h"
#import "ShouldGrandfatherStatistics.h"
#import "UserNotificationsSPI.h"
#import "WKAPICast.h"
#import "WKError.h"
#import "WKHTTPCookieStoreInternal.h"
#import "WKNSArray.h"
#import "WKNSURLAuthenticationChallenge.h"
#import "WKPreferencesInternal.h"
#import "WKSecurityOriginInternal.h"
#import "WKWebViewInternal.h"
#import "WKWebsiteDataRecordInternal.h"
#import "WebKit-Swift.h"
#import "WebNotification.h"
#import "WebNotificationManagerProxy.h"
#import "WebPageProxy.h"
#import "WebPushDaemonConstants.h"
#import "WebPushMessage.h"
#import "WebResourceLoadStatisticsStore.h"
#import "WebsiteDataFetchOption.h"
#import "WebsiteDataStoreClientCocoa.h"
#import "_WKNotificationDataInternal.h"
#import "_WKResourceLoadStatisticsThirdPartyInternal.h"
#import "_WKWebPushActionInternal.h"
#import "_WKWebsiteDataStoreConfigurationInternal.h"
#import "_WKWebsiteDataStoreDelegate.h"
#import <Network/Network.h>
#import <WebCore/Credential.h>
#import <WebCore/RegistrableDomain.h>
#import <WebCore/ResourceResponse.h>
#import <WebCore/SerializedCryptoKeyWrap.h>
#import <WebCore/ServiceWorkerClientData.h>
#import <WebCore/WebCoreObjCExtras.h>
#import <WebCore/WebCorePersistentCoders.h>
#import <wtf/BlockPtr.h>
#import <wtf/Borrow.h>
#import <wtf/CallbackAggregator.h>
#import <wtf/TZoneMallocInlines.h>
#import <wtf/URL.h>
#import <wtf/Vector.h>
#import <wtf/WeakObjCPtr.h>
#import <wtf/cocoa/RuntimeApplicationChecksCocoa.h>
#import <wtf/cocoa/SpanCocoa.h>
#import <wtf/cocoa/TypeCastsCocoa.h>
#import <wtf/cocoa/VectorCocoa.h>
#import <wtf/darwin/DispatchExtras.h>
#import <wtf/persistence/PersistentDecoder.h>
#import <wtf/persistence/PersistentEncoder.h>
#import <wtf/text/CString.h>

#if PLATFORM(IOS_FAMILY)
#import "UIKitSPI.h"
#endif

#if ENABLE(SCREEN_TIME)
#import <pal/cocoa/ScreenTimeSoftLink.h>
#endif

@interface WKWebsiteDataStore (WKWebPushHandling)
- (void)_handleWebPushAction:(_WKWebPushAction *)webPushAction;
@end

namespace WebKit {

RetainPtr<_WKNotificationData> createNotificationData(const WebCore::NotificationData& data)
{
    return adoptNS([[_WKNotificationData alloc] _initWithCoreData:data]);
}

} // namespace WebKit

#if PLATFORM(IOS)

@interface _WKWebsiteDataStoreBSActionHandler : NSObject <_UIApplicationBSActionHandler> {
    BlockPtr<WKWebsiteDataStore *(_WKWebPushAction *)> _webPushActionHandler;
}
+ (_WKWebsiteDataStoreBSActionHandler *)shared;
- (void)setWebPushActionHandler:(WKWebsiteDataStore *(^)(_WKWebPushAction *action))handler;
- (BOOL)handleNotificationResponse:(UNNotificationResponse *)response;
@end

@interface _WKWebsiteDataStoreNotificationCenterDelegate : NSObject <UNUserNotificationCenterDelegate>
@end

@implementation _WKWebsiteDataStoreNotificationCenterDelegate

- (void)userNotificationCenter:(UNUserNotificationCenter *)center didReceiveNotificationResponse:(UNNotificationResponse *)response withCompletionHandler:(void (^)())completionHandler
{
#if PLATFORM(IOS)
    [WKWebsiteDataStore handleNotificationResponse:response];
#endif
    completionHandler();
}

@end

#endif

@implementation WKWebsiteDataStore {
    RetainPtr<NSArray> _proxyConfigurations;
}

WK_OBJECT_DISABLE_DISABLE_KVC_IVAR_ACCESS;

- (instancetype)init
{
    if (linkedOnOrAfterSDKWithBehavior(SDKAlignedBehavior::WKWebsiteDataStoreInitReturningNil))
        [NSException raise:NSGenericException format:@"Calling [WKWebsiteDataStore init] is not supported."];
    
    if (!(self = [super init]))
        return nil;

    RELEASE_LOG_ERROR(Storage, "Application is calling [WKWebsiteDataStore init], which is not supported");
    API::Object::constructInWrapper<WebKit::WebsiteDataStore>(self, WebKit::WebsiteDataStoreConfiguration::create(WebKit::IsPersistent::No), PAL::SessionID::generateEphemeralSessionID());

    return self;
}

- (void)dealloc
{
    if (WebCoreObjCScheduleDeallocateOnMainRunLoop(WKWebsiteDataStore.class, self))
        return;

    SUPPRESS_UNRETAINED_ARG _websiteDataStore->WebKit::WebsiteDataStore::~WebsiteDataStore();

    [super dealloc];
}

+ (BOOL)supportsSecureCoding
{
    return YES;
}

- (instancetype)initWithCoder:(NSCoder *)coder
{
    if ([coder decodeBoolForKey:@"isDefaultDataStore"])
        return [[WKWebsiteDataStore defaultDataStore] retain];
    return [[WKWebsiteDataStore nonPersistentDataStore] retain];
}

- (void)encodeWithCoder:(NSCoder *)coder
{
    if (self == [WKWebsiteDataStore defaultDataStore]) {
        [coder encodeBool:YES forKey:@"isDefaultDataStore"];
        return;
    }

    ASSERT(!self.persistent);
}

+ (WKWebsiteDataStore *)dataStoreForIdentifier:(NSUUID *)identifier
{
    return [self _dataStoreForValidatedIdentifier:[self _checkedIdentifier:identifier]];
}

#pragma mark WKObject protocol implementation

- (API::Object&)_apiObject
{
    return *_websiteDataStore;
}

- (WebKit::WebsiteDataStore *)_websiteDataStoreForSwift
{
    return _websiteDataStore.get();
}

static WallTime toSystemClockTime(NSDate *date)
{
    ASSERT(date);
    return WallTime::fromRawSeconds(date.timeIntervalSince1970);
}

- (void)removeDataOfTypes:(NSSet *)dataTypes modifiedSince:(NSDate *)date completionHandler:(void (^)(void))completionHandler
{
    auto completionHandlerCopy = makeBlockPtr(completionHandler);
    protect(*_websiteDataStore)->removeData(WebKit::toWebsiteDataTypes(dataTypes), toSystemClockTime(date ? date : [NSDate distantPast]), [completionHandlerCopy] {
        completionHandlerCopy();
    });
}

static Vector<WebKit::WebsiteDataRecord> toWebsiteDataRecords(NSArray *dataRecords)
{
    Vector<WebKit::WebsiteDataRecord> result;

    for (WKWebsiteDataRecord *dataRecord in dataRecords)
        result.append(dataRecord->_websiteDataRecord->websiteDataRecord());

    return result;
}

- (void)removeDataOfTypes:(NSSet *)dataTypes forDataRecords:(NSArray *)dataRecords completionHandler:(void (^)(void))completionHandler
{
    auto completionHandlerCopy = makeBlockPtr(completionHandler);

    protect(*_websiteDataStore)->removeData(WebKit::toWebsiteDataTypes(dataTypes), toWebsiteDataRecords(dataRecords), [completionHandlerCopy] {
        completionHandlerCopy();
    });
}

+ (void)removeDataStoreForIdentifier:(NSUUID *)identifier completionHandler:(void(^)(NSError *))completionHandler
{
    [self _removeDataStoreWithIdentifier:identifier completionHandler:completionHandler];
}

- (void)setProxyConfigurations:(NSArray<nw_proxy_config_t> *)proxyConfigurations
{
    _proxyConfigurations = adoptNS([proxyConfigurations copy]);
    if (!_proxyConfigurations || !_proxyConfigurations.get().count) {
        protect(*_websiteDataStore)->clearProxyConfigData();
        return;
    }

    Vector<std::pair<Vector<uint8_t>, std::optional<WTF::UUID>>> configDataVector;
    // FIXME: Remove the suppression once https://github.com/llvm/llvm-project/pull/230818 is deployed (rdar://189710680).
    for (SUPPRESS_UNRETAINED_LOCAL nw_proxy_config_t proxyConfig in _proxyConfigurations.get()) {
        RetainPtr<NSData> agentData = adoptNS((NSData *)nw_proxy_config_copy_agent_data(proxyConfig));

        uuid_t proxyIdentifier;
        nw_proxy_config_get_identifier(proxyConfig, proxyIdentifier);

        configDataVector.append({ makeVector(agentData.get()), WTF::UUID::tryCreate(proxyIdentifier) });
    }

    protect(*_websiteDataStore)->setProxyConfigData(WTF::move(configDataVector));
}

- (NSArray<nw_proxy_config_t> *)proxyConfigurations
{
    return _proxyConfigurations.get();
}

struct WKWebsiteData {
    std::optional<HashMap<WebCore::ClientOrigin, HashMap<String, String>>> localStorage;
};

- (void)fetchDataOfTypes:(NSSet<NSString *> *)dataTypes completionHandler:(void(^)(NSData *, NSError *))completionHandler
{
    Vector<WebKit::WebsiteDataType> dataTypesToEncode;
    // FIXME: Remove the suppression once https://github.com/llvm/llvm-project/pull/230818 is deployed (rdar://189710680).
    for (SUPPRESS_UNRETAINED_LOCAL NSString *dataType in dataTypes) {
        if ([dataType isEqualToString:WKWebsiteDataTypeLocalStorage]) {
            dataTypesToEncode.append(WebKit::WebsiteDataType::LocalStorage);
            continue;
        }

        NSString *unsupportedPrefix = @"This API does not support fetching: ";
        RetainPtr<NSString> unsupportedMessage = [unsupportedPrefix stringByAppendingString:dataType];
        NSDictionary *userInfo = @{ NSLocalizedDescriptionKey : unsupportedMessage.get(), };

        completionHandler(nullptr, adoptNS([[NSError alloc] initWithDomain:WKErrorDomain code:WKErrorUnknown userInfo:userInfo]).get());

        return;
    }

    auto data = Box<WKWebsiteData>::create();

    Ref callbackAggregator = CallbackAggregator::create([completionHandler = makeBlockPtr(completionHandler), dataTypesToEncode = WTF::move(dataTypesToEncode), data] {
        WTF::Persistence::Encoder encoder;
        constexpr unsigned currentWKWebsiteDataSerializationVersion = 1;
        encoder << currentWKWebsiteDataSerializationVersion;
        encoder << dataTypesToEncode;

        for (auto& dataTypeToEncode : borrow(dataTypesToEncode)) {
            switch (dataTypeToEncode) {
            case WebKit::WebsiteDataType::LocalStorage:
                if (!data->localStorage) {
                    NSDictionary *userInfo = @{ NSLocalizedDescriptionKey : @"Unknown error occurred while fetching data.", };
                    completionHandler(nullptr, adoptNS([[NSError alloc] initWithDomain:WKErrorDomain code:WKErrorUnknown userInfo:userInfo]).get());

                    return;
                }

                encoder << data->localStorage.value();
                break;
            default:
                ASSERT_NOT_REACHED();
                break;
            }
        }

        completionHandler(toNSData(encoder.span()).get(), nullptr);
    });

    if ([dataTypes containsObject:WKWebsiteDataTypeLocalStorage]) {
        protect(*_websiteDataStore)->fetchLocalStorage([callbackAggregator, data](auto&& localStorage) {
            data->localStorage = WTF::move(localStorage);
        });
    }
}

- (void)restoreData:(NSData *)data completionHandler:(void(^)(NSError *))completionHandler
{
    WTF::Persistence::Decoder decoder(span(data));

    std::optional<unsigned> currentWKWebsiteDataSerializationVersion;
    decoder >> currentWKWebsiteDataSerializationVersion;

    if (!currentWKWebsiteDataSerializationVersion) {
        NSDictionary *userInfo = @{ NSLocalizedDescriptionKey : @"Version number is missing.", };
        completionHandler(adoptNS([[NSError alloc] initWithDomain:WKErrorDomain code:WKErrorUnknown userInfo:userInfo]).get());

        return;
    }

    std::optional<Vector<WebKit::WebsiteDataType>> encodedDataTypes;
    decoder >> encodedDataTypes;

    if (!encodedDataTypes) {
        NSDictionary *userInfo = @{ NSLocalizedDescriptionKey : @"List of encoded data types is missing.", };
        completionHandler(adoptNS([[NSError alloc] initWithDomain:WKErrorDomain code:WKErrorUnknown userInfo:userInfo]).get());

        return;
    }

    auto error = Box<RetainPtr<NSError>>::create(nil);

    Ref callbackAggregator = CallbackAggregator::create([completionHandler = makeBlockPtr(completionHandler), error] {
        if (*error)
            completionHandler(error->get());
        else
            completionHandler(nullptr);
    });

    for (auto& encodedDataType : borrow(*encodedDataTypes)) {
        switch (encodedDataType) {
        case WebKit::WebsiteDataType::LocalStorage: {
            std::optional<HashMap<WebCore::ClientOrigin, HashMap<String, String>>> localStorage;
            decoder >> localStorage;

            if (!localStorage) {
                NSDictionary *userInfo = @{ NSLocalizedDescriptionKey : @"Encoded local storage data is missing.", };
                *error = adoptNS([[NSError alloc] initWithDomain:WKErrorDomain code:WKErrorUnknown userInfo:userInfo]).get();

                return;
            }

            if (!localStorage->isEmpty()) {
                protect(*_websiteDataStore)->restoreLocalStorage(WTF::move(*localStorage), [callbackAggregator, error](bool restoreSucceeded) {
                    if (!restoreSucceeded) {
                        NSDictionary *userInfo = @{ NSLocalizedDescriptionKey : @"Unknown error occurred while restoring data.", };
                        *error = adoptNS([[NSError alloc] initWithDomain:WKErrorDomain code:WKErrorUnknown userInfo:userInfo]).get();
                    }
                });
            }

            break;
        }
        default:
            ASSERT_NOT_REACHED();
            break;
        }
    }
}

@end

@implementation WKWebsiteDataStore (WKPrivateObjC)

+ (void)_removeDataStoreWithIdentifier:(NSUUID *)identifier completionHandler:(void(^)(NSError* error))completionHandler
{
    if (!identifier)
        return completionHandler(adoptNS([[NSError alloc] initWithDomain:@"WKWebSiteDataStore" code:WKErrorUnknown userInfo:@{ NSLocalizedDescriptionKey:@"Identifier is nil" }]).get());

    auto completionHandlerCopy = makeBlockPtr(completionHandler);
    auto uuid = WTF::UUID::fromNSUUID(identifier);
    if (!uuid)
        return completionHandler(adoptNS([[NSError alloc] initWithDomain:@"WKWebSiteDataStore" code:WKErrorUnknown userInfo:@{ NSLocalizedDescriptionKey:@"Identifier is invalid" }]).get());

    WebKit::WebsiteDataStore::removeDataStoreWithIdentifier(*uuid, [completionHandlerCopy](const String& errorString) {
        if (errorString.isEmpty())
            return completionHandlerCopy(nil);

        completionHandlerCopy(adoptNS([[NSError alloc] initWithDomain:@"WKWebSiteDataStore" code:WKErrorUnknown userInfo:@{ NSLocalizedDescriptionKey:errorString.createNSString().get() }]).get());
    });
}

- (instancetype)_initWithConfiguration:(_WKWebsiteDataStoreConfiguration *)configuration
{
    if (!(self = [super init]))
        return nil;

    auto sessionID = configuration.isPersistent ? PAL::SessionID::generatePersistentSessionID() : PAL::SessionID::generateEphemeralSessionID();
    API::Object::constructInWrapper<WebKit::WebsiteDataStore>(self, Ref { *configuration->_configuration }->copy(), sessionID);
    protect(*_websiteDataStore)->resolveDirectoriesAsynchronously();

    return self;
}

+ (instancetype)_storeWithConfiguration:(_WKWebsiteDataStoreConfiguration *)configuration
{
    return adoptNS([[WKWebsiteDataStore alloc] _initWithConfiguration:configuration]).autorelease();
}

- (void)_fetchDataRecordsOfTypes:(NSSet<NSString *> *)dataTypes withOptions:(_WKWebsiteDataStoreFetchOptions)options completionHandler:(void (^)(NSArray<WKWebsiteDataRecord *> *))completionHandler
{
    auto completionHandlerCopy = makeBlockPtr(completionHandler);

    OptionSet<WebKit::WebsiteDataFetchOption> fetchOptions;
    if (options & _WKWebsiteDataStoreFetchOptionComputeSizes)
        fetchOptions.add(WebKit::WebsiteDataFetchOption::ComputeSizes);

    protect(*_websiteDataStore)->fetchData(WebKit::toWebsiteDataTypes(dataTypes), fetchOptions, [completionHandlerCopy = WTF::move(completionHandlerCopy)](auto websiteDataRecords) {
        auto elements = WTF::map(websiteDataRecords, [](auto& websiteDataRecord) -> RefPtr<API::Object> {
            return API::WebsiteDataRecord::create(WTF::move(websiteDataRecord));
        });

        completionHandlerCopy(wrapper(API::Array::create(WTF::move(elements))).get());
    });
}

- (void)_loadedSubresourceDomainsFor:(WKWebView *)webView completionHandler:(void (^)(NSArray<NSString *> *domains))completionHandler
{
    if (!webView) {
        completionHandler(nil);
        return;
    }

    RefPtr page = [webView _page].get();
    if (!page) {
        completionHandler(nil);
        return;
    }
    
    page->getLoadedSubresourceDomains([completionHandler = makeBlockPtr(completionHandler)] (Vector<WebCore::RegistrableDomain>&& loadedSubresourceDomains) {
        Vector<RefPtr<API::Object>> apiDomains = WTF::map(loadedSubresourceDomains, [](auto& domain) -> RefPtr<API::Object> {
            return API::String::create(String(domain.string()));
        });
        completionHandler(wrapper(API::Array::create(WTF::move(apiDomains))).get());
    });
}

- (id <_WKWebsiteDataStoreDelegate>)_delegate
{
    return _delegate.getAutoreleased();
}

- (void)set_delegate:(id <_WKWebsiteDataStoreDelegate>)delegate
{
    _delegate = delegate;
    RetainPtr holder = adoptNS([[WKWebsiteDataStoreClientHolder alloc] initWithDataStore:self delegate:delegate]);
    protect(*_websiteDataStore)->setClient(WebKit::WebsiteDataStoreClientCocoa::create(holder.get()));
}

+ (WKNotificationManagerRef)_sharedServiceWorkerNotificationManager
{
    LOG(Push, "Accessing _sharedServiceWorkerNotificationManager");
    return WebKit::toAPI(&WebKit::WebNotificationManagerProxy::serviceWorkerManagerSingleton());
}

- (void)_appBoundDomains:(void (^)(NSArray<NSString *> *))completionHandler
{
#if ENABLE(APP_BOUND_DOMAINS)
    protect(*_websiteDataStore)->getAppBoundDomains([completionHandler = makeBlockPtr(completionHandler)](auto& domains) mutable {
        auto apiDomains = WTF::map(domains, [](auto& domain) -> RefPtr<API::Object> {
            return API::String::create(domain.string());
        });
        completionHandler(wrapper(API::Array::create(WTF::move(apiDomains))).get());
    });
#else
    completionHandler(nil);
#endif
}

- (void)_appBoundSchemes:(void (^)(NSArray<NSString *> *))completionHandler
{
#if ENABLE(APP_BOUND_DOMAINS)
    protect(*_websiteDataStore)->getAppBoundSchemes([completionHandler = makeBlockPtr(completionHandler)](auto& schemes) mutable {
        auto apiSchemes = WTF::map(schemes, [](auto& scheme) -> RefPtr<API::Object> {
            return API::String::create(scheme);
        });
        completionHandler(wrapper(API::Array::create(WTF::move(apiSchemes))).get());
    });
#else
    completionHandler(nil);
#endif
}

- (void)_getPendingPushMessage:(void(^)(NSDictionary *))completionHandler
{
    RELEASE_LOG(Push, "Getting pending push message");

    protect(protect(*_websiteDataStore)->networkProcess())->getPendingPushMessage(_websiteDataStore->sessionID(), [completionHandler = makeBlockPtr(completionHandler)] (const auto& message) {
        RetainPtr<NSDictionary> result;
        if (message)
            result = message->toDictionary();
        RELEASE_LOG(Push, "Giving application %d pending push messages", result ? 1 : 0);
        completionHandler(result.get());
    });
}


-(void)_getPendingPushMessages:(void(^)(NSArray<NSDictionary *> *))completionHandler
{
    RELEASE_LOG(Push, "Getting pending push messages");

    protect(protect(*_websiteDataStore)->networkProcess())->getPendingPushMessages(_websiteDataStore->sessionID(), [completionHandler = makeBlockPtr(completionHandler)] (const Vector<WebKit::WebPushMessage>& messages) {
        auto result = adoptNS([[NSMutableArray alloc] initWithCapacity:messages.size()]);
        for (auto& message : borrow(messages))
            [result addObject:message.toDictionary().get()];

        RELEASE_LOG(Push, "Giving application %zu pending push messages", messages.size());
        completionHandler(result.get());
    });
}

-(void)_processPushMessage:(NSDictionary *)pushMessageDictionary completionHandler:(void(^)(bool wasProcessed))completionHandler
{
    auto pushMessage = WebKit::WebPushMessage::fromDictionary(pushMessageDictionary);
    if (!pushMessage) {
        RELEASE_LOG_ERROR(Push, "Asked to handle an invalid push message");
        completionHandler(false);
        return;
    }

    protect(*_websiteDataStore)->processPushMessage(WTF::move(*pushMessage), [completionHandler = makeBlockPtr(completionHandler)] (bool wasProcessed) {
        RELEASE_LOG(Push, "Push message processing complete. Callback result: %d", wasProcessed);
        completionHandler(wasProcessed);
    });
}

-(void)_processWebCorePersistentNotificationClick:(const WebCore::NotificationData&)constNotificationData completionHandler:(void(^)(bool))completionHandler
{
    WebCore::NotificationData notificationData = constNotificationData;

#if ENABLE(DECLARATIVE_WEB_PUSH)
    if (!notificationData.navigateURL.isEmpty() && _websiteDataStore->configuration().isDeclarativeWebPushEnabled()) {
        RELEASE_LOG(Push, "Sending persistent notification clicked with default action URL. Requesting navigation to it now.");

        protect(_websiteDataStore->client())->navigationToNotificationActionURL(notificationData.navigateURL);
        completionHandler(true);
        return;
    }
#endif

    RELEASE_LOG(Push, "Sending persistent notification click from origin %" SENSITIVE_LOG_STRING " to network process to handle", makeUTF8CString(notificationData.originString));

    notificationData.sourceSession = _websiteDataStore->sessionID();
    protect(protect(*_websiteDataStore)->networkProcess())->processNotificationEvent(notificationData, WebCore::NotificationEventType::Click, [completionHandler = makeBlockPtr(completionHandler)] (bool wasProcessed) {
        RELEASE_LOG(Push, "Notification click event processing complete. Callback result: %d", wasProcessed);
        completionHandler(wasProcessed);
    });
}

-(void)_processPersistentNotificationClick:(NSDictionary *)notificationDictionaryRepresentation completionHandler:(void(^)(bool))completionHandler
{
    auto notificationData = WebCore::NotificationData::fromDictionary(notificationDictionaryRepresentation);
    if (!notificationData) {
        RELEASE_LOG_ERROR(Push, "Asked to handle a persistent notification click with an invalid notification dictionary representation");
        completionHandler(false);
        return;
    }

    [self _processWebCorePersistentNotificationClick:*notificationData completionHandler:WTF::move(completionHandler)];
}

-(void)_processWebCorePersistentNotificationClose:(const WebCore::NotificationData&)notificationData completionHandler:(void(^)(bool))completionHandler
{
    RELEASE_LOG(Push, "Sending persistent notification close from origin %" SENSITIVE_LOG_STRING " to network process to handle", makeUTF8CString(notificationData.originString));

    protect(protect(*_websiteDataStore)->networkProcess())->processNotificationEvent(notificationData, WebCore::NotificationEventType::Close, [completionHandler = makeBlockPtr(completionHandler)] (bool wasProcessed) {
        RELEASE_LOG(Push, "Notification close event processing complete. Callback result: %d", wasProcessed);
        completionHandler(wasProcessed);
    });
}

-(void)_processPersistentNotificationClose:(NSDictionary *)notificationDictionaryRepresentation completionHandler:(void(^)(bool))completionHandler
{
    auto notificationData = WebCore::NotificationData::fromDictionary(notificationDictionaryRepresentation);
    if (!notificationData) {
        RELEASE_LOG_ERROR(Push, "Asked to handle a persistent notification click with an invalid notification dictionary representation");
        completionHandler(false);
        return;
    }

    [self _processWebCorePersistentNotificationClose:*notificationData completionHandler:WTF::move(completionHandler)];
}

-(void)_getBackgroundFetchState:(NSString *) identifier completionHandler:(void(^)(NSDictionary *state))completionHandler
{
    protect(protect(*_websiteDataStore)->networkProcess())->getBackgroundFetchState(_websiteDataStore->sessionID(), identifier, [completionHandler = makeBlockPtr(completionHandler)] (auto state) {
        RetainPtr dictionary = state ? state->toDictionary() : nil;
        completionHandler(dictionary.get());
    });
}

-(void)_scopeURL:(NSURL *)scopeURL hasPushSubscriptionForTesting:(void(^)(BOOL))completionHandler
{
    auto completionHandlerCopy = makeBlockPtr(completionHandler);
    protect(protect(*_websiteDataStore)->networkProcess())
        ->hasPushSubscriptionForTesting(_websiteDataStore->sessionID(), scopeURL, [completionHandlerCopy](bool result) {
            completionHandlerCopy(result);
        });
}

-(void)_setCompletionHandlerForRemovalFromNetworkProcess:(void(^)(NSError* error))completionHandler
{
    protect(*_websiteDataStore)->setCompletionHandlerForRemovalFromNetworkProcess([completionHandlerCopy = makeBlockPtr(completionHandler)](auto errorMessage) {
        if (!errorMessage.isEmpty())
            return completionHandlerCopy(adoptNS([[NSError alloc] initWithDomain:@"WKWebSiteDataStore" code:WKErrorUnknown userInfo:@{ NSLocalizedDescriptionKey:errorMessage.createNSString().get() }]).get());

        return completionHandlerCopy(nil);
    });
}

+ (void)_setDisabledSecurityFlagsForTesting:(NSArray<NSString *> *)flagNames
{
#if defined(ENGINEERING_BUILD) && ENGINEERING_BUILD
    WebKit::SecurityFlagsController::singleton().setDisabledFlagsNamedForTesting(makeVector<String>(flagNames));
#endif // ENGINEERING_BUILD
}

+ (void)_requestDisabledSecurityFlagsForTesting
{
#if defined(ENGINEERING_BUILD) && ENGINEERING_BUILD
    WebKit::SecurityFlagsController::singleton().requestRemoteListForTesting();
#endif // ENGINEERING_BUILD
}

+ (NSNumber *)_isSecurityFlagEnabledInUIProcessForTesting:(NSString *)flagName
{
#if defined(ENGINEERING_BUILD) && ENGINEERING_BUILD
    auto name = String { flagName };
    if (auto enabled = WebKit::securityFlags().isFlagEnabledNamedForTesting(name))
        return [NSNumber numberWithBool:*enabled];
#endif // ENGINEERING_BUILD
    return nil;
}

+ (void)_setWebPushActionHandler:(WKWebsiteDataStore *(^)(_WKWebPushAction *))handler
{
#if PLATFORM(IOS)
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        [UIApplication.sharedApplication _registerBSActionHandler:_WKWebsiteDataStoreBSActionHandler.shared];

        if (!UNUserNotificationCenter.currentNotificationCenter.delegate) {
            static NeverDestroyed<RetainPtr<_WKWebsiteDataStoreNotificationCenterDelegate>> notificationDelegate = adoptNS([[_WKWebsiteDataStoreNotificationCenterDelegate alloc] init]);
            UNUserNotificationCenter.currentNotificationCenter.delegate = notificationDelegate.get().get();
        }
    });
    [_WKWebsiteDataStoreBSActionHandler.shared setWebPushActionHandler:handler];
#else
    // FIXME: Implement for macOS
    UNUSED_PARAM(handler);
#endif
}

+ (BOOL)handleNotificationResponse:(UNNotificationResponse *)response
{
#if PLATFORM(IOS)
    return [_WKWebsiteDataStoreBSActionHandler.shared handleNotificationResponse:response];
#else
    return NO;
#endif
}

- (void)_handleNextPushMessageWithCompletionHandler:(void(^)())completionHandler
{
    [self _getPendingPushMessage:^(NSDictionary *payload) {
        if (!payload) {
            completionHandler();
            return;
        }

        [self _processPushMessage:payload completionHandler:^(bool showedNotification) {
            [self _handleNextPushMessageWithCompletionHandler:completionHandler];
        }];
    }];
}

- (void)_handleWebPushAction:(_WKWebPushAction *)webPushAction
{
    UIBackgroundTaskIdentifier backgroundTaskIdentifier = [webPushAction beginBackgroundTaskForHandling];
    auto completionHandler = ^{
#if PLATFORM(IOS)
        [UIApplication.sharedApplication endBackgroundTask:backgroundTaskIdentifier];
#else
        UNUSED_PARAM(backgroundTaskIdentifier);
#endif
    };

    if ([webPushAction.type isEqualToString:_WKWebPushActionTypePushEvent])
        [self _handleNextPushMessageWithCompletionHandler:completionHandler];
    else if ([webPushAction.type isEqualToString:_WKWebPushActionTypeNotificationClick]) {
        RELEASE_ASSERT(webPushAction.coreNotificationData);
        [self _processWebCorePersistentNotificationClick:*webPushAction.coreNotificationData completionHandler:^(bool) {
            completionHandler();
        }];
    } else if ([webPushAction.type isEqualToString:_WKWebPushActionTypeNotificationClose]) {
        RELEASE_ASSERT(webPushAction.coreNotificationData);
        [self _processWebCorePersistentNotificationClose:*webPushAction.coreNotificationData completionHandler:^(bool) {
            completionHandler();
        }];
    } else {
        RELEASE_LOG_ERROR(Push, "Unhandled webPushAction: %@", webPushAction);
        completionHandler();
    }
}

- (void)_installMockParentalControlsURLFilterForTestingWithBlockedURLs:(NSArray<NSURL *> *)blockedURLs completionHandler:(void(^)(void))completionHandler
{
    [self _installMockParentalControlsURLFilterForTestingWithBlockedURLs:blockedURLs replacementData:nil completionHandler:completionHandler];
}

- (void)_installMockParentalControlsURLFilterForTestingWithBlockedURLs:(NSArray<NSURL *> *)blockedURLs replacementData:(NSData *)replacementData completionHandler:(void(^)(void))completionHandler
{
#if HAVE(WEBCONTENTRESTRICTIONS)
    auto urls = makeVector<URL>(blockedURLs);

    protect(*_websiteDataStore)->installMockParentalControlsURLFilterForTesting(WTF::move(urls), span(replacementData), [completionHandler = makeBlockPtr(completionHandler)] {
        completionHandler();
    });
#else
    completionHandler();
#endif
}

@end

#if PLATFORM(IOS)

@implementation _WKWebsiteDataStoreBSActionHandler

+ (_WKWebsiteDataStoreBSActionHandler *)shared
{
    static NeverDestroyed<RetainPtr<_WKWebsiteDataStoreBSActionHandler>> shared = adoptNS([[_WKWebsiteDataStoreBSActionHandler alloc] init]);
    return shared.get().get();
}

- (void)setWebPushActionHandler:(WKWebsiteDataStore *(^)(_WKWebPushAction *))handler
{
    RELEASE_ASSERT(handler);
    _webPushActionHandler = handler;
}

- (BOOL)handleNotificationResponse:(UNNotificationResponse *)response
{
    RetainPtr<_WKWebPushAction> webPushAction = [_WKWebPushAction _webPushActionWithNotificationResponse:response];
    if (!webPushAction)
        return NO;

    dispatch_async(mainDispatchQueueSingleton(), ^{
        RetainPtr dataStore = _WKWebsiteDataStoreBSActionHandler.shared->_webPushActionHandler.get()(webPushAction.get());
        [dataStore _handleWebPushAction:webPushAction.get()];
    });

    return YES;
}

- (NSSet<BSAction *> *)_respondToApplicationActions:(NSSet<BSAction *> *)applicationActions fromTransitionContext:(FBSSceneTransitionContext *)transitionContext
{
    RetainPtr unhandled = adoptNS([[NSMutableSet alloc] init]);

    for (RetainPtr action : makeVector<RetainPtr<BSAction>>(applicationActions.allObjects)) {
        NSDictionary *object = [action.get().info objectForSetting:WebKit::WebPushD::pushActionSetting];
        _WKWebPushAction *pushAction = [_WKWebPushAction webPushActionWithDictionary:object];
        if (!pushAction) {
            [unhandled addObject:action];
            continue;
        }

        RetainPtr dataStoreForPushAction = _webPushActionHandler.get()(pushAction);
        if (dataStoreForPushAction) {
            [dataStoreForPushAction _handleWebPushAction:pushAction];
            if (action.get().canSendResponse)
                [action sendResponse:BSActionResponse.response];
        } else {
            RELEASE_LOG_ERROR(Push, "Unable to handle a _WKWebPushAction: Client did not return a valid WKWebsiteDataStore");
            if (action.get().canSendResponse)
                [action sendResponse:[BSActionResponse responseForError:adoptNS([[NSError alloc] initWithDomain:WKErrorDomain code:WKErrorUnknown userInfo:nil]).get()]];
        }
    }

    return unhandled.autorelease();
}

@end

#endif // PLATFORM(IOS)
