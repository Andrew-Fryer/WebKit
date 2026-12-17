//
// Copyright (C) 2008-2021 Apple Inc. All rights reserved.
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

#if canImport(SQLite3)
import SQLite3
#endif
@_spi(SQLite) internal import WebCore
import WebKit_Internal
import wtf

#if canImport(os)
import os
#endif

private let maximumSizeForValuesKeptInMemory: UInt32 = 1024
private let createItemTableStatementAlternative: StaticString =
    "CREATE TABLE IF NOT EXISTS ItemTable (key TEXT UNIQUE ON CONFLICT REPLACE, value BLOB NOT NULL ON CONFLICT FAIL)"
private let createItemTableStatement: StaticString =
    "CREATE TABLE ItemTable (key TEXT UNIQUE ON CONFLICT REPLACE, value BLOB NOT NULL ON CONFLICT FAIL)"

// PUBLIC_LOG_STRING, which ends one allItems() message; SQLiteStorageArea.cpp checks that the two match.
#if canImport(os)
private let readFromCacheFailureSuffix = "{public}s"
#else
private let readFromCacheFailureSuffix = "s"
#endif

private enum Statement: UInt32, SQLiteStatementKey {
    case countItems
    case deleteItem
    case deleteAllItems
    case getItem
    case getAllItems
    case setItem

    var sql: SQLText {
        switch self {
        case .countItems:
            "SELECT COUNT(*) FROM ItemTable"
        case .deleteItem:
            "DELETE FROM ItemTable WHERE key=?"
        case .deleteAllItems:
            "DELETE FROM ItemTable"
        case .getItem:
            "SELECT value FROM ItemTable WHERE key=?"
        case .getAllItems:
            "SELECT key, value FROM ItemTable"
        case .setItem:
            "INSERT INTO ItemTable VALUES (?, ?)"
        }
    }
}

private enum ItemLookup {
    case found(WTF.String)
    case failed(WebKit.StorageError)
}

// Like CheckedUint32: records whether any step overflowed.
private struct CheckedSize {
    private(set) var value: UInt32
    private(set) var hasOverflowed = false

    init(_ value: UInt32) {
        self.value = value
    }

    mutating func add(_ amount: UInt32) {
        let (result, overflow) = value.addingReportingOverflow(amount)
        value = result
        hasOverflowed = hasOverflowed || overflow
    }

    mutating func subtract(_ amount: UInt32) {
        let (result, overflow) = value.subtractingReportingOverflow(amount)
        value = result
        hasOverflowed = hasOverflowed || overflow
    }
}

extension WebKit.SQLiteStorageAreaItemChange {
    fileprivate init(oldValue: WTF.String) {
        self.init()
        self.oldValue = oldValue
    }

    fileprivate static func failure(_ error: WebKit.StorageError) -> Self {
        var change = Self()
        change.error = .init(error)
        return change
    }
}

private func logDatabaseError(_ message: Swift.String, _ database: SQLiteDatabase) {
    WebKit.LogChannel.Storage().releaseLog
        .error(
            "SQLiteStorageArea::\(message, privacy: .public) (\(database.lastErrorCode)) - \(database.lastErrorMessage, privacy: .public)"
        )
}

private func matches(_ sql: Swift.String, _ statement: StaticString) -> Bool {
    sql.utf8.elementsEqual(statement.description.utf8)
}

extension WebKit.SQLiteStorageArea {
    private var database: SQLiteDatabase { SQLiteDatabase(sqliteConnection()) }

    private static func prepared(
        _ database: SQLiteDatabase,
        _ key: Statement,
        _ failureMessage: Swift.String,
        _ bind: (inout SQLiteStatement) throws(SQLiteError) -> Void = { _ in }
    ) -> SQLiteStatement? {
        do throws(SQLiteError) {
            var statement = try database.statement(key)
            // Logs before the statement is reset, so the message is the bind's.
            do throws(SQLiteError) {
                try bind(&statement)
            } catch {
                logDatabaseError(failureMessage, database)
                return nil
            }
            return statement
        } catch {
            logDatabaseError(failureMessage, database)
            return nil
        }
    }

    private func prepared(
        _ database: SQLiteDatabase,
        _ key: Statement,
        _ failureMessage: Swift.String,
        _ bind: (inout SQLiteStatement) throws(SQLiteError) -> Void = { _ in }
    ) -> SQLiteStatement? {
        Self.prepared(database, key, failureMessage, bind)
    }

    private static func queryDatabaseIsEmpty(_ database: SQLiteDatabase) -> Bool {
        guard var statement = prepared(database, .countItems, "isEmpty failed on executing statement") else {
            return true
        }
        guard let count = try? statement.firstRow({ $0.int32(0) }) else {
            logDatabaseError("isEmpty failed on executing statement", database)
            return true
        }

        return count == 0
    }

    private static func closeDatabase(_ database: SQLiteDatabase, transaction: inout WebCore.SQLiteTransactionHandle) {
        if transaction.id != 0 {
            let activeTransaction = exchange(&transaction, with: WebCore.SQLiteTransactionHandle())
            _ = try? database.commitKeptTransaction(activeTransaction)
        }
        if database.isOpen {
            _ = try? database.close()
        }
    }

    @cxx
    @implementation
    static func closeForDestruction(
        _ connection: WebCore.SQLiteConnection,
        _ transactionHandle: WebCore.SQLiteTransactionHandle,
        _ path: WTF.String,
        _ hasCache: Bool,
        _ cacheIsEmpty: Bool
    ) -> Bool {
        let database = SQLiteDatabase(connection)
        var transaction = transactionHandle
        let databaseIsEmpty: Bool
        if hasCache {
            databaseIsEmpty = cacheIsEmpty
        } else {
            databaseIsEmpty = isDatabaseEmptyForDestruction(database, transaction: &transaction, path: path)
        }
        closeDatabase(database, transaction: &transaction)
        return databaseIsEmpty
    }

    private static func isDatabaseEmptyForDestruction(
        _ database: SQLiteDatabase,
        transaction: inout WebCore.SQLiteTransactionHandle,
        path: WTF.String
    ) -> Bool {
        if !database.isOpen {
            guard FileSystem.fileExists(path) else {
                return true
            }
            if let error = open(database, path: path, creatingParentDirectory: true) {
                let code = error.extendedCode
                if (code & 0xFF) == SQLITE_IOERR {
                    closeDatabase(database, transaction: &transaction)
                } else if code == SQLITE_CORRUPT || code == SQLITE_NOTADB {
                    closeDatabase(database, transaction: &transaction)
                    WebKit.LogChannel.Storage().releaseLog
                        .error(
                            "SQLiteStorageArea::handleDatabaseCorruption deletes corrupted database file '\(path.description, privacy: .private)'"
                        )
                    _ = WebCore.SQLiteFileSystem.deleteDatabaseFile(path)
                    return true
                }
                WebKit.LogChannel.Storage().releaseLog
                    .error("SQLiteStorageArea::prepareDatabase failed to open database at '\(path.description, privacy: .private)'")
                return true
            }
            if !createTableIfNecessary(database) {
                _ = try? database.close()
                return true
            }
        }

        guard database.isOpen else {
            return true
        }
        return queryDatabaseIsEmpty(database)
    }

    @cxx
    @implementation
    func isEmpty() -> Bool {
        assertIsOnQueue()

        if hasCache() {
            return cacheIsEmpty()
        }

        let database = self.database
        guard prepareDatabase(database, creatingIfNotExists: false), database.isOpen else {
            return true
        }

        return Self.queryDatabaseIsEmpty(database)
    }

    @cxx
    @implementation
    func clear() {
        assertIsOnQueue()

        close()
        WebKit.LogChannel.Storage().releaseLog
            .log("SQLiteStorageArea::clear deletes database file \(self.m_path.description, privacy: .private)")
        _ = WebCore.SQLiteFileSystem.deleteDatabaseFile(m_path)
        notifyListenersAboutClearForSwift()
    }

    @cxx
    @implementation
    func close() {
        close(database)
    }

    @cxx
    @implementation
    func handleLowMemoryWarning() {
        assertIsOnQueue()

        let database = self.database
        if database.isOpen {
            database.releaseMemory()
        }
    }

    @cxx
    @implementation
    func commitTransactionIfNecessary() {
        commitTransactionIfNecessary(database)
    }

    @cxx
    @implementation
    func allItems() -> WebKit.SQLiteStorageAreaItems {
        assertIsOnQueue()

        let database = self.database
        guard prepareDatabase(database, creatingIfNotExists: false), database.isOpen else {
            return WebKit.SQLiteStorageAreaItems()
        }

        var items = WebKit.SQLiteStorageAreaItems()
        if hasCache() {
            items.reserveInitialCapacity(cacheCount())
            let keys = cachedKeys()
            for index in 0..<keys.size() {
                if !hasCache() {
                    WebKit.LogChannel.Storage().releaseLog.error("SQLiteStorageArea::allItems cache deleted during read from cache")
                    return WebKit.SQLiteStorageAreaItems()
                }

                let key = keys[index]
                guard let entry = cachedValue(key).value else {
                    preconditionFailure()
                }

                if !entry.string.isNull() {
                    Self.addItem(&items, key, entry.string)
                    continue
                }

                switch itemFromDatabase(database, key) {
                case .found(let value):
                    Self.addItem(&items, key, value)
                case .failed(let error):
                    WebKit.LogChannel.Storage().releaseLog
                        .error(
                            "SQLiteStorageArea::allItems failed during read from cache (\(error.rawValue))\(readFromCacheFailureSuffix, privacy: .public)"
                        )
                    return WebKit.SQLiteStorageAreaItems()
                }
            }
            return items
        }

        // Import from database.
        // Ensure that statement goes out of scope before handleDatabaseErrorIfNeeded(). Otherwise, close() fails while the statement is live.
        do throws(SQLiteError) {
            guard var statement = prepared(database, .getAllItems, "allItems failed on creating statement") else {
                return WebKit.SQLiteStorageAreaItems()
            }

            resetCache()
            try statement.forEachRow { row in
                let key = row.text(0)
                let value = row.utf16String(1)
                if !key.isNull() && !value.isNull() {
                    Self.addItem(&items, key, value)
                    updateCacheEntry(key, value)
                }
            }
        } catch {
            logDatabaseError("allItems failed on executing statement", database)
            handleDatabaseErrorIfNeeded(database, error.extendedCode)
        }

        return items
    }

    @cxx
    @implementation
    func writeItem(_ key: WTF.String, _ value: WTF.String) -> WebKit.SQLiteStorageAreaItemChange {
        let database = self.database
        guard prepareDatabase(database, creatingIfNotExists: true) else {
            return .failure(.Database)
        }

        guard requestSpace(key, value) else {
            return .failure(.QuotaExceeded)
        }

        startTransactionIfNecessary(database)

        let oldValue: WTF.String
        switch item(database, key) {
        case .found(let existingValue):
            oldValue = existingValue
        case .failed(let error):
            if error != .ItemNotFound {
                return .failure(error) // Database error.
            }
            oldValue = WTF.String()
        }

        // Ensure that statement goes out of scope before handleDatabaseErrorIfNeeded(). Otherwise, close() fails while the statement is live.
        do throws(SQLiteError) {
            let statement = prepared(database, .setItem, "setItem failed on creating statement") { statement throws(SQLiteError) in
                try statement.bind(text: key, at: 1)
                try statement.bind(utf16Blob: value, at: 2)
            }
            guard var statement else {
                return .failure(.Database)
            }
            try statement.execute()
        } catch {
            logDatabaseError("setItem failed on stepping statement", database)
            handleDatabaseErrorIfNeeded(database, error.extendedCode)
            return .failure(.Database)
        }

        return .init(oldValue: oldValue)
    }

    @cxx
    @implementation
    func deleteItem(_ key: WTF.String) -> WebKit.SQLiteStorageAreaItemChange {
        let database = self.database
        guard prepareDatabase(database, creatingIfNotExists: false) else {
            return .failure(.Database)
        }

        guard database.isOpen else {
            return .failure(.ItemNotFound)
        }

        startTransactionIfNecessary(database)
        guard case .found(let oldValue) = item(database, key) else {
            return .failure(.ItemNotFound)
        }

        // Ensure that statement goes out of scope before handleDatabaseErrorIfNeeded(). Otherwise, close() fails while the statement is live.
        do throws(SQLiteError) {
            let statement = prepared(database, .deleteItem, "removeItem failed on creating statement") { statement throws(SQLiteError) in
                try statement.bind(text: key, at: 1)
            }
            guard var statement else {
                return .failure(.Database)
            }
            try statement.execute()
        } catch {
            logDatabaseError("removeItem failed on executing statement", database)
            handleDatabaseErrorIfNeeded(database, error.extendedCode)
            return .failure(.Database)
        }

        return .init(oldValue: oldValue)
    }

    @cxx
    @implementation
    func deleteAllItems() -> WebKit.SQLiteStorageAreaError {
        let database = self.database
        guard prepareDatabase(database, creatingIfNotExists: false) else {
            return .init(.Database)
        }

        if hasCache() && cacheIsEmpty() {
            return .init(.ItemNotFound)
        }

        if hasCache() {
            resetCache()
        }

        guard database.isOpen else {
            return .init(.ItemNotFound)
        }

        startTransactionIfNecessary(database)

        // Ensure that statement goes out of scope before handleDatabaseErrorIfNeeded(). Otherwise, close() fails while the statement is live.
        do throws(SQLiteError) {
            guard var statement = prepared(database, .deleteAllItems, "clear failed on creating statement") else {
                return .init(.Database)
            }
            try statement.execute()
        } catch {
            logDatabaseError("clear failed on executing statement", database)
            handleDatabaseErrorIfNeeded(database, error.extendedCode)
            return .init(.Database)
        }

        if database.changes <= 0 {
            return .init(.ItemNotFound)
        }

        return nil
    }

    // The member C++ calls; Swift's own callers use updateCacheEntry, which borrows its Strings.
    @cxx
    @implementation
    func updateCacheIfNeeded(_ key: WTF.String, _ value: WTF.String) {
        updateCacheEntry(key, value)
    }

    private func updateCacheEntry(_ key: WTF.String, _ value: WTF.String) {
        if !hasCache() {
            return
        }

        let entry = cachedValue(key).value
        let oldKeySize = entry?.keySize ?? 0
        let oldValueSize = entry?.size ?? 0
        let keySize = key.sizeInBytes()
        let valueSize = value.sizeInBytes()

        var newCacheSize = CheckedSize(cacheSize())
        // Null value means to remove.
        if value.isNull() {
            removeCachedValue(key)
            newCacheSize.subtract(oldKeySize)
            newCacheSize.subtract(oldValueSize)
        } else {
            let storedKeySize = entry != nil ? oldKeySize : keySize
            setCachedValue(key, valueSize > maximumSizeForValuesKeptInMemory ? WTF.String() : value, valueSize, storedKeySize)
            newCacheSize.subtract(oldKeySize)
            newCacheSize.subtract(oldValueSize)
            newCacheSize.add(storedKeySize)
            newCacheSize.add(valueSize)
        }

        if newCacheSize.hasOverflowed {
            WebKit.LogChannel.Storage().releaseLog
                .error(
                    "SQLiteStorageArea::updateCacheIfNeeded newCacheSize has overflowed: cacheSize - \(self.cacheSize()), oldKeySize - \(oldKeySize), oldValueSize - \(oldValueSize), keySize - \(keySize), valueSize - \(valueSize), will recompute"
                )
            var recomputedSize: UInt32 = 0
            let keys = cachedKeys()
            for index in 0..<keys.size() {
                recomputedSize += cachedValue(keys[index]).value?.size ?? 0
            }
            setCacheSize(recomputedSize)
            return
        }

        setCacheSize(newCacheSize.value)
    }

    private func close(_ database: SQLiteDatabase) {
        assertIsOnQueue()

        deleteCache()
        commitTransactionIfNecessary(database)
        if database.isOpen {
            _ = try? database.close()
        }
    }

    private func commitTransactionIfNecessary(_ database: SQLiteDatabase) {
        guard hasTransaction else {
            return
        }
        let transaction = exchange(&m_transaction, with: WebCore.SQLiteTransactionHandle())
        _ = try? database.commitKeptTransaction(transaction)
    }

    // ID 0 is no transaction.
    private var hasTransaction: Bool { m_transaction.id != 0 }

    @inline(always)
    private func item(_ database: SQLiteDatabase, _ key: WTF.String) -> ItemLookup {
        if hasCache() {
            guard let entry = cachedValue(key).value else {
                return .failed(.ItemNotFound)
            }

            if !entry.string.isNull() {
                return .found(entry.string)
            }
        }

        return itemFromDatabase(database, key)
    }

    @inline(always)
    private func itemFromDatabase(_ database: SQLiteDatabase, _ key: WTF.String) -> ItemLookup {
        guard prepareDatabase(database, creatingIfNotExists: false) else {
            return .failed(.Database)
        }

        guard database.isOpen else {
            return .failed(.ItemNotFound)
        }

        // Ensure that statement goes out of scope before handleDatabaseErrorIfNeeded(). Otherwise, close() fails while the statement is live.
        do throws(SQLiteError) {
            let statement = prepared(database, .getItem, "getItemFromDatabase failed on creating statement") {
                statement throws(SQLiteError) in
                try statement.bind(text: key, at: 1)
            }
            guard var statement else {
                return .failed(.Database)
            }
            if let value = try statement.firstRow({ $0.utf16String(0) }) {
                return .found(value)
            }
            return .failed(.ItemNotFound)
        } catch {
            logDatabaseError("getItemFromDatabase failed on stepping statement", database)
            handleDatabaseErrorIfNeeded(database, error.extendedCode)
            return .failed(.Database)
        }
    }

    private func requestSpace(_ key: WTF.String, _ value: WTF.String) -> Bool {
        if !hasCache() {
            return key.sizeInBytes() &+ value.sizeInBytes() <= quotaForSwift()
        }

        if value.isNull() {
            return true
        }

        var newCacheSize = CheckedSize(cacheSize())
        if let entry = cachedValue(key).value {
            newCacheSize.subtract(entry.size)
        } else {
            newCacheSize.add(key.sizeInBytes())
        }
        newCacheSize.add(value.sizeInBytes())
        if newCacheSize.hasOverflowed {
            return false
        }

        return newCacheSize.value <= quotaForSwift()
    }

    // True when it deleted the database file.
    @discardableResult
    private func handleDatabaseErrorIfNeeded(_ database: SQLiteDatabase, _ databaseError: Int32) -> Bool {
        if (databaseError & 0xFF) == SQLITE_IOERR {
            close(database)
            return false
        }

        if databaseError == SQLITE_CORRUPT || databaseError == SQLITE_NOTADB {
            close(database)

            WebKit.LogChannel.Storage().releaseLog
                .error(
                    "SQLiteStorageArea::handleDatabaseCorruption deletes corrupted database file '\(self.m_path.description, privacy: .private)'"
                )
            _ = WebCore.SQLiteFileSystem.deleteDatabaseFile(m_path)
            return true
        }

        return false
    }

    private func prepareDatabase(_ database: SQLiteDatabase, creatingIfNotExists: Bool) -> Bool {
        if database.isOpen {
            return true
        }

        return openDatabase(database, creatingIfNotExists: creatingIfNotExists)
    }

    // Out of line so the open path's logger and error values stay off the already-open check.
    @inline(never)
    private func openDatabase(_ database: SQLiteDatabase, creatingIfNotExists: Bool) -> Bool {
        var databaseExists = FileSystem.fileExists(m_path)
        if !creatingIfNotExists && !databaseExists {
            return true
        }

        var openError = open(database, creatingParentDirectory: true)
        if let error = openError, handleDatabaseErrorIfNeeded(database, error.extendedCode) {
            databaseExists = false
            if !creatingIfNotExists {
                return true
            }

            // Try again after deleting corrupted database file.
            openError = open(database, creatingParentDirectory: false)
        }

        if openError != nil {
            WebKit.LogChannel.Storage().releaseLog
                .error("SQLiteStorageArea::prepareDatabase failed to open database at '\(self.m_path.description, privacy: .private)'")
            return false
        }

        if !createTableIfNecessary(database) {
            _ = try? database.close()
            return false
        }

        if !databaseExists {
            resetCache()
        }

        return true
    }

    private static func open(_ database: SQLiteDatabase, path: WTF.String, creatingParentDirectory: Bool) -> SQLiteError? {
        if creatingParentDirectory {
            _ = FileSystem.makeAllDirectories(FileSystem.parentPath(path))
        }
        do throws(SQLiteError) {
            try database.open(path: path.description, mode: .readWriteCreate, options: [.canSuspendWhileLocked])
            return nil
        } catch {
            return error
        }
    }

    private func open(_ database: SQLiteDatabase, creatingParentDirectory: Bool) -> SQLiteError? {
        Self.open(database, path: m_path, creatingParentDirectory: creatingParentDirectory)
    }

    private static func createTableIfNecessary(_ database: SQLiteDatabase) -> Bool {
        let statement = database.tableSQL("ItemTable")
        if matches(statement, createItemTableStatement) || matches(statement, createItemTableStatementAlternative) {
            return true
        }

        // Table exists but statement is wrong; drop it.
        if !statement.isEmpty {
            do throws(SQLiteError) {
                try database.execute("DROP TABLE ItemTable")
            } catch {
                logDatabaseError("createTableIfNecessary failed to drop existing item table", database)
                return false
            }
        }

        // Table does not exist.
        do throws(SQLiteError) {
            try database.execute(SQLText(stringLiteral: createItemTableStatement))
        } catch {
            logDatabaseError("createTableIfNecessary failed to create item table", database)
            return false
        }

        return true
    }

    private func createTableIfNecessary(_ database: SQLiteDatabase) -> Bool {
        Self.createTableIfNecessary(database)
    }

    @inline(always)
    private func startTransactionIfNecessary(_ database: SQLiteDatabase) {
        if hasTransaction && database.wasRolledBackBySQLite(m_transaction) {
            database.rollbackKeptTransaction(exchange(&m_transaction, with: WebCore.SQLiteTransactionHandle()))
        }

        if hasTransaction {
            return
        }

        beginTransaction(database)
    }

    // Out of line so that the quick return above does not pay for this part's stack frame.
    @inline(never)
    private func beginTransaction(_ database: SQLiteDatabase) {
        m_transaction = database.beginKeptTransaction(.immediate)
        scheduleTransactionCommit()
    }
}
