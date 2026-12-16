/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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

#pragma once

#include "SandboxExtension.h"
#include "WebsiteData.h"
#include "WebsiteDataFetchOption.h"
#include "WebsiteDataRecord.h"
#include "WebsiteDataStoreConfiguration.h"
#include "WebsiteDataType.h"
#include <WebCore/PermissionState.h>
#include <WebCore/RegistrableDomain.h>
#include <WebCore/SecurityOriginData.h>
#include <wtf/CompletionHandler.h>
#include <wtf/FileSystem.h>
#include <wtf/HashMap.h>
#include <wtf/HashSet.h>
#include <wtf/MainThread.h>
#include <wtf/OptionSet.h>
#include <wtf/RefCountable.h>
#include <wtf/URL.h>
#include <wtf/URLHash.h>
#include <wtf/UUID.h>
#include <wtf/Vector.h>
#include <wtf/WallTime.h>
#include <wtf/text/WTFString.h>

namespace WebKit {

// The instantiations the website data store's Swift members take, return or box.
using WebsiteDataRecordHashMap = HashMap<String, WebsiteDataRecord>;
using WebsiteDataRecordVector = Vector<WebsiteDataRecord>;
using RegistrableDomainHashSet = HashSet<WebCore::RegistrableDomain>;
using DoubleVector = Vector<double>;
using WebsiteDataStringVector = Vector<String>;
using WebsiteDataUUIDVector = Vector<WTF::UUID>;
using WebsiteDataOriginVector = Vector<WebCore::SecurityOriginData>;
using PermissionStateHandlerBox = CompletionHandlerBox<void(WebCore::PermissionState)>;
using OptionalPermissionStateHandlerBox = CompletionHandlerBox<void(std::optional<WebCore::PermissionState>)>;
using WebsiteDataTypeOptionSet = OptionSet<WebsiteDataType>;
using WebsiteDataFetchOptionSet = OptionSet<WebsiteDataFetchOption>;
using WebsiteDataRecordVectorHandlerBox = CompletionHandlerBox<void(WebsiteDataRecordVector&&)>;
using WebsiteDataCompletionHandler = CompletionHandler<void(WebsiteData&&)>;
using WebsiteDataValueCompletionHandler = CompletionHandler<void(WebsiteData)>;
using SecurityOriginDataHashSet = HashSet<WebCore::SecurityOriginData>;
using SecurityOriginDataHashSetCompletionHandler = CompletionHandler<void(SecurityOriginDataHashSet&&)>;
using WebsiteDataRegistrableDomainVector = Vector<WebCore::RegistrableDomain>;
using WebsiteDataRegistrableDomainVectorCompletionHandler = CompletionHandler<void(WebsiteDataRegistrableDomainVector&&)>;

inline void callOnMainRunLoopFromSwift(CompletionHandler<void()>&& handler)
{
    callOnMainRunLoop([handler = WTF::move(handler)] mutable {
        handler();
    });
}

// What the directory resolution on the store's queue returns: the resolved directories and the media keys salt.
struct ResolvedDirectories {
    WebsiteDataStoreConfiguration::Directories directories;
    FileSystem::Salt mediaKeysStorageSalt;
};

// The sandbox-extension and origin helpers that take a StringView, for Swift, which can make a StringView but cannot
// pass one safely to a function whose parameter has no lifetime annotation.
inline String resolveAndCreateReadWriteDirectory(const String& path)
{
    return resolveAndCreateReadWriteDirectoryForSandboxExtension(path);
}

inline std::optional<WebCore::SecurityOriginData> securityOriginDataFromDatabaseIdentifier(const String& identifier)
{
    return WebCore::SecurityOriginData::fromDatabaseIdentifier(identifier);
}

// Merges what the fetch sources return into one record per display name, in the order of a HashMap (the Swift fetch aggregator holds it).
class WebsiteDataRecordCollector {
public:
    void add(const WebsiteData&, OptionSet<WebsiteDataFetchOption>);
    Vector<WebsiteDataRecord> takeRecords();

private:
    HashMap<String, WebsiteDataRecord> m_records;
};

} // namespace WebKit
