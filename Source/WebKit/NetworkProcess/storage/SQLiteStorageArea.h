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

#pragma once

#include "StorageAreaBase.h"
#include <WebCore/SQLiteConnection.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/WorkQueue.h>

namespace WebKit {

// FIXME: (rdar://170854276) Swift cannot spell a class template specialization; these aliases go when it can.
using SQLiteStorageAreaItems = HashMap<String, String>;
using SQLiteStorageAreaError = std::optional<StorageError>;

// What writeItem() and deleteItem() return: the item's old value, or the error.
// FIXME: (rdar://192728798) A plain struct, because a 16-byte std::expected returned from @cxx @implementation does not
// write its engaged flag; this becomes std::expected<String, StorageError> when it does.
struct SQLiteStorageAreaItemChange {
    String oldValue;
    SQLiteStorageAreaError error;
};

// A value over 1 KB keeps only its size; its string is null.
struct SQLiteStorageAreaCachedValue {
    String string;
    unsigned size { 0 };
    unsigned keySize { 0 };
};

class SWIFT_PRIVATE_FILEID("WebKit/SQLiteStorageArea.swift") SQLiteStorageArea final : public StorageAreaBase, public RefCounted<SQLiteStorageArea> {
    WTF_MAKE_TZONE_ALLOCATED(SQLiteStorageArea);
public:
    static Ref<SQLiteStorageArea> create(unsigned quota, const WebCore::ClientOrigin&, const String& path, Ref<WorkQueue>&&);
    ~SQLiteStorageArea();

    void close();
    void handleLowMemoryWarning();
    void commitTransactionIfNecessary();
    void clear() final;

    SWIFT_UNSAFE void ref() const final { RefCounted::ref(); }
    SWIFT_UNSAFE void deref() const final { RefCounted::deref(); }

private:
    struct Cache {
        HashMap<String, SQLiteStorageAreaCachedValue> values;
        unsigned size { 0 };
    };

    SQLiteStorageArea(unsigned quota, const WebCore::ClientOrigin&, const String& path, Ref<WorkQueue>&&);

    // StorageAreaBase
    Type type() const final { return StorageAreaBase::Type::SQLite; };
    StorageType storageType() const final { return StorageAreaBase::StorageType::Local; };
    bool isEmpty() final;
    SQLiteStorageAreaItems allItems() final;
    std::expected<void, StorageError> setItem(std::optional<IPC::Connection::UniqueID>, std::optional<StorageAreaImplIdentifier>, String&& key, String&& value, const String& urlString) final;
    std::expected<void, StorageError> removeItem(IPC::Connection::UniqueID, StorageAreaImplIdentifier, const String& key, const String& urlString) final;
    std::expected<void, StorageError> clear(IPC::Connection::UniqueID, StorageAreaImplIdentifier, const String& urlString) final;

    // FIXME: (rdar://186220315) Swift does not see the members inherited from StorageAreaBase, so setItem, removeItem and
    // clear call these Swift halves. They take String&& or const String&, which @cxx @implementation cannot take over, so
    // they stay C++ even when Swift does see the members.
    SQLiteStorageAreaItemChange writeItem(String key, String value);
    SQLiteStorageAreaItemChange deleteItem(String key);
    SQLiteStorageAreaError deleteAllItems();
    void updateCacheIfNeeded(String key, String value);
    void scheduleTransactionCommit();
    static bool closeForDestruction(WebCore::SQLiteConnection&, WebCore::SQLiteTransactionHandle, String path, bool hasCache, bool cacheIsEmpty);

    // For Swift, which cannot call HashMap's member templates that take forwarding references, and which would copy m_cache
    // to call a member of it. All but hasCache, resetCache and deleteCache need the cache.
    static void addItem(SQLiteStorageAreaItems& items, String key, String value) { items.add(WTF::move(key), WTF::move(value)); }
    bool hasCache() const { return !!m_cache; }
    void resetCache() { m_cache.emplace(); }
    void deleteCache() { m_cache.reset(); }
    unsigned cacheSize() const { return m_cache->size; }
    void setCacheSize(unsigned size) { m_cache->size = size; }
    std::optional<SQLiteStorageAreaCachedValue> cachedValue(const String& key) const { return m_cache->values.getOptional(key); }
    void setCachedValue(String key, String string, unsigned size, unsigned keySize) { m_cache->values.set(WTF::move(key), SQLiteStorageAreaCachedValue { WTF::move(string), size, keySize }); }
    void removeCachedValue(const String& key) { m_cache->values.remove(key); }
    bool cacheIsEmpty() const { return m_cache->values.isEmpty(); }
    unsigned cacheCount() const { return m_cache->values.size(); }
    Vector<String> cachedKeys() const { return copyToVector(m_cache->values.keys()); }

    // For Swift, which copies the Ref to read m_connection. m_connection owns the connection and is never reassigned.
    WebCore::SQLiteConnection& sqliteConnection() const SWIFT_RETURNS_UNRETAINED { return m_connection.get(); }

    // For Swift, whose assert() is not compiled where ASSERT_WITH_SECURITY_IMPLICATION is.
    void assertIsOnQueue() const { assertIsCurrent(m_queue.get()); }

    // FIXME: (rdar://186220315) Swift does not see the members inherited from StorageAreaBase; these go when it does, but
    // setItem, removeItem and clear stay C++.
    unsigned quotaForSwift() const { return quota(); }
    void notifyListenersAboutClearForSwift() { notifyListenersAboutClear(); }

    String m_path;
    const Ref<WorkQueue> m_queue;
    const Ref<WebCore::SQLiteConnection> m_connection;
    WebCore::SQLiteTransactionHandle m_transaction;
    std::optional<Cache> m_cache;
};

} // namespace WebKit

SPECIALIZE_TYPE_TRAITS_BEGIN(WebKit::SQLiteStorageArea)
    static bool isType(const WebKit::StorageAreaBase& area) { return area.type() == WebKit::StorageAreaBase::Type::SQLite; }
SPECIALIZE_TYPE_TRAITS_END()
