/*
 * Copyright (C) 2015-2021 Apple Inc. All rights reserved.
 * Copyright (C) 2016-2026 Apple Inc. All rights reserved.
 * Copyright (C) 2025 Apple Inc. All rights reserved.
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

#include "config.h"
#include "SQLiteIDBStoreTypes.h"

#include "IDBKeyData.h"
#include "IDBSerialization.h"
#include "Logging.h"
#include "SQLiteDatabase.h"
#include <sqlite3.h>
#include <wtf/StdLibExtras.h>

namespace WebCore {

// SQLiteIDBStore.swift compares SQLite's results to these values.
static_assert(!SQLITE_OK && SQLITE_ROW == 100 && SQLITE_DONE == 101);

// The IDBKEY collation of both SQLite stores: a key that does not decode sorts after the other one (the file store),
// or as the in-memory store has it, after when the first does not decode and before when the second does not.
static int sqliteIDBCollate(int aLength, const void* a, int bLength, const void* b, int secondKeyFailure)
{
    // There's no way to indicate an error to SQLite - we have to return a sorting decision.
    IDBKeyData keyA;
    if (!deserializeIDBKeyData(unsafeMakeSpan(static_cast<const uint8_t*>(a), aLength), keyA)) {
        LOG_ERROR("Unable to deserialize key A in collation function.");
        return 1;
    }
    IDBKeyData keyB;
    if (!deserializeIDBKeyData(unsafeMakeSpan(static_cast<const uint8_t*>(b), bLength), keyB)) {
        LOG_ERROR("Unable to deserialize key B in collation function.");
        return secondKeyFailure;
    }
    return keyA.compare(keyB);
}

bool sqliteIDBOpenMemoryDatabase(SQLiteDatabase& database)
{
    if (!database.open(SQLiteDatabase::inMemoryPath())) {
        RELEASE_LOG_ERROR(IndexedDB, "SQLiteIDBStore::getOrEstablishDatabaseInfo: Failed to open in-memory database (%d) - %" PUBLIC_LOG_STRING, database.lastError(), database.lastErrorMsg());
        return false;
    }
    return true;
}

void sqliteIDBPrepareOpenedMemoryDatabase(SQLiteDatabase& database)
{
    database.disableThreadingChecks();
    // A smaller cache for private browsing (negative: in KB, not pages). No WAL: the database is not a file.
    if (!database.executeCommand("PRAGMA cache_size = -512;"_s))
        LOG_ERROR("SQLite in-memory database could not set cache_size");
    database.setCollationFunction("IDBKEY"_s, [](int aLength, const void* a, int bLength, const void* b) {
        return sqliteIDBCollate(aLength, a, bLength, b, -1);
    });
}

void sqliteIDBLogOpenFailure(const String& databasePath, SQLiteDatabase& database)
{
    RELEASE_LOG_ERROR(IndexedDB, "SQLiteIDBStore::getOrEstablishDatabaseInfo: Failed to open database at path '%" PUBLIC_LOG_STRING "' (%d) - %" PUBLIC_LOG_STRING, makeUTF8CString(databasePath), database.lastError(), database.lastErrorMsg());
}

void sqliteIDBLogMismatchedMetadataVersion()
{
    RELEASE_LOG(IndexedDB, "migrateIDBDatabaseInfoTableIfNecessary: Found mismatched metadata version; will upgrade again");
}

void sqliteIDBLogMissingObjectStore(const String& function)
{
    RELEASE_LOG_ERROR(IndexedDB, "SQLiteIDBStore::%" PUBLIC_LOG_STRING ": object store cannot be found in database", makeUTF8CString(function));
}

void sqliteIDBLogMissingDatabaseInfo(const String& function)
{
    RELEASE_LOG_ERROR(IndexedDB, "SQLiteIDBStore::%" PUBLIC_LOG_STRING ": database info is null", makeUTF8CString(function));
}

void sqliteIDBPrepareOpenedDatabase(SQLiteDatabase& database)
{
    database.disableThreadingChecks();
    database.enableAutomaticWALTruncation();
    database.setCollationFunction("IDBKEY"_s, [](int aLength, const void* a, int bLength, const void* b) {
        return sqliteIDBCollate(aLength, a, bLength, b, 1);
    });
}

} // namespace WebCore
