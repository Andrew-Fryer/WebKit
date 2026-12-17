/*
 * Copyright (C) 2008-2021 Apple Inc. All rights reserved.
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

#include "config.h"
#include "SQLiteStorageArea.h"

#include "Logging.h"
#include <WebCore/SQLiteFileSystem.h>
#include <wtf/FileSystem.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

WTF_MAKE_TZONE_ALLOCATED_IMPL(SQLiteStorageArea);

constexpr Seconds transactionDuration { 500_ms };

// SQLiteStorageArea.swift ends one allItems() message with this text.
#if USE(OS_LOG)
static_assert(std::string_view { PUBLIC_LOG_STRING } == "{public}s");
#else
static_assert(std::string_view { PUBLIC_LOG_STRING } == "s");
#endif

Ref<SQLiteStorageArea> SQLiteStorageArea::create(unsigned quota, const WebCore::ClientOrigin& origin, const String& path, Ref<WorkQueue>&& workQueue)
{
    return adoptRef(*new SQLiteStorageArea(quota, origin, path, WTF::move(workQueue)));
}

SQLiteStorageArea::SQLiteStorageArea(unsigned quota, const WebCore::ClientOrigin& origin, const String& path, Ref<WorkQueue>&& workQueue)
    : StorageAreaBase(quota, origin)
    , m_path(path)
    , m_queue(WTF::move(workQueue))
    , m_connection(WebCore::SQLiteConnection::create())
{
    assertIsCurrent(m_queue.get());
}

SQLiteStorageArea::~SQLiteStorageArea()
{
    assertIsCurrent(m_queue.get());
    weakPtrFactory().revokeAll();

    bool hasCache = m_cache.has_value();
    bool cacheIsEmpty = hasCache && m_cache->values.isEmpty();
    m_cache.reset();

    auto transaction = std::exchange(m_transaction, { });
    bool databaseIsEmpty = closeForDestruction(m_connection.get(), transaction, m_path, hasCache, cacheIsEmpty);
    if (databaseIsEmpty) {
        RELEASE_LOG(Storage, "SQLiteStorageArea::~SQLiteStorageArea deletes empty database file %" PRIVATE_LOG_STRING, makeUTF8CString(m_path));
        WebCore::SQLiteFileSystem::deleteDatabaseFile(m_path);
    }
}

void SQLiteStorageArea::scheduleTransactionCommit()
{
    m_queue->dispatchAfter(transactionDuration, [weakThis = WeakPtr { *this }] {
        if (RefPtr protectedThis = weakThis.get())
            protectedThis->commitTransactionIfNecessary();
    });
}

std::expected<void, StorageError> SQLiteStorageArea::setItem(std::optional<IPC::Connection::UniqueID> connection, std::optional<StorageAreaImplIdentifier> storageAreaImplID, String&& key, String&& value, const String& urlString)
{
    assertIsCurrent(m_queue.get());

    auto change = writeItem(key, value);
    if (change.error)
        return makeUnexpected(*change.error);

    if (connection && storageAreaImplID)
        dispatchEvents(*connection, *storageAreaImplID, key, change.oldValue, value, urlString);
    updateCacheIfNeeded(WTF::move(key), WTF::move(value));

    return { };
}

std::expected<void, StorageError> SQLiteStorageArea::removeItem(IPC::Connection::UniqueID connection, StorageAreaImplIdentifier storageAreaImplID, const String& key, const String& urlString)
{
    assertIsCurrent(m_queue.get());

    auto change = deleteItem(key);
    if (change.error)
        return makeUnexpected(*change.error);

    dispatchEvents(connection, storageAreaImplID, key, change.oldValue, String(), urlString);
    updateCacheIfNeeded(key, { });

    return { };
}

std::expected<void, StorageError> SQLiteStorageArea::clear(IPC::Connection::UniqueID connection, StorageAreaImplIdentifier storageAreaImplID, const String& urlString)
{
    assertIsCurrent(m_queue.get());

    if (auto error = deleteAllItems())
        return makeUnexpected(*error);

    dispatchEvents(connection, storageAreaImplID, String(), String(), String(), urlString);

    return { };
}

} // namespace WebKit
