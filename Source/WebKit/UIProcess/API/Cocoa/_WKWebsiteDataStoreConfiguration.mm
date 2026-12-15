/*
 * Copyright (C) 2017-2021 Apple Inc. All rights reserved.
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
#import "_WKWebsiteDataStoreConfigurationInternal.h"

#import "TimeBasedEvictionMode.h"
#import "UnifiedOriginStorageLevel.h"
#import <WebCore/SecurityOriginData.h>
#import <WebCore/WebCoreObjCExtras.h>
#import <wtf/Borrow.h>
#import <wtf/RetainPtr.h>
#import <wtf/text/CString.h>

@implementation _WKWebsiteDataStoreConfiguration

- (instancetype)init
{
    self = [super init];
    if (!self)
        return nil;

    API::Object::constructInWrapper<WebKit::WebsiteDataStoreConfiguration>(self, WebKit::IsPersistent::Yes);

    return self;
}

- (instancetype)initNonPersistentConfiguration
{
    self = [super init];
    if (!self)
        return nil;

    API::Object::constructInWrapper<WebKit::WebsiteDataStoreConfiguration>(self, WebKit::IsPersistent::No);

    return self;
}

- (void)dealloc
{
    if (WebCoreObjCScheduleDeallocateOnMainRunLoop(_WKWebsiteDataStoreConfiguration.class, self))
        return;
    SUPPRESS_UNRETAINED_ARG _configuration->~WebsiteDataStoreConfiguration();
    [super dealloc];
}

- (API::Object&)_apiObject
{
    return *_configuration;
}

- (WebKit::WebsiteDataStoreConfiguration *)_configurationForSwift
{
    return _configuration.get();
}

- (NSDictionary *)proxyConfiguration
{
    return (__bridge NSDictionary *)_configuration->proxyConfiguration();
}

- (void)setProxyConfiguration:(NSDictionary *)configuration
{
    Ref { *_configuration }->setProxyConfiguration((__bridge CFDictionaryRef)adoptNS([configuration copy]).get());
}

- (NSArray<NSString *> *)mockPushSubscriptionOriginsForTesting
{
    auto& origins = _configuration->mockPushSubscriptionOriginsForTesting();
    RetainPtr result = adoptNS([[NSMutableArray alloc] initWithCapacity:origins.size()]);
    for (auto& origin : borrow(origins))
        [result addObject:origin.toString().createNSString().get()];
    return result.autorelease();
}

- (void)setMockPushSubscriptionOriginsForTesting:(NSArray<NSString *> *)originStrings
{
    Vector<WebCore::SecurityOriginData> origins(ReserveCapacityTag { }, originStrings.count);
    for (NSString *originString in originStrings) {
        auto origin = WebCore::SecurityOriginData::fromURL(URL { String { originString } });
        if (origin.isNull() || origin.isOpaque())
            continue;

        origins.append(WTF::move(origin));
    }
    SUPPRESS_UNCOUNTED_ARG _configuration->setMockPushSubscriptionOriginsForTesting(WTF::move(origins));
}

@end

// The WKDirectories initializers (WebKitCocoaEntries) check their argument and call these only with a valid one.
@implementation _WKWebsiteDataStoreConfiguration (WKStorageConstruction)

- (instancetype)initWithValidatedIdentifier:(NSUUID *)identifier
{
    self = [super init];
    if (!self)
        return nil;

    auto uuid = WTF::UUID::fromNSUUID(identifier);
    RELEASE_ASSERT(uuid && uuid->isValid());
    API::Object::constructInWrapper<WebKit::WebsiteDataStoreConfiguration>(self, *uuid);

    return self;
}

- (instancetype)initWithValidatedDirectory:(NSString *)path
{
    self = [super init];
    if (!self)
        return nil;

    RELEASE_ASSERT(path);
    API::Object::constructInWrapper<WebKit::WebsiteDataStoreConfiguration>(self, path, path);

    return self;
}

@end
