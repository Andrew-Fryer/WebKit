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

@_spi(IDBServer) @_spi(Testing) internal import WebCore
internal import WebCore_Private

/// An IndexedDB backing store for the store tests, which call it from C++ through this module's generated header.
///
/// Each member has the shape of the server's call into the store, with its results in `inout` arguments.
public final class TestIDBBackingStore {
    private let store: IDBServerBackingStore

    private init(_ identifier: WebCore.IDBDatabaseIdentifier, _ kind: IDBBackingStoreKind) {
        store = IDBServerBackingStore(identifier: identifier, kind: kind)
    }

    /// The store in memory.
    public static func makeMemory(_ identifier: WebCore.IDBDatabaseIdentifier) -> TestIDBBackingStore {
        TestIDBBackingStore(identifier, .memory)
    }

    /// The SQLite store on a database in memory.
    public static func makeSQLiteMemory(_ identifier: WebCore.IDBDatabaseIdentifier) -> TestIDBBackingStore {
        TestIDBBackingStore(identifier, .sqliteMemory)
    }

    /// The SQLite store on a file in `databaseDirectory`.
    public static func makeSQLite(_ identifier: WebCore.IDBDatabaseIdentifier, _ databaseDirectory: WTF.String) -> TestIDBBackingStore {
        TestIDBBackingStore(identifier, .sqlite(databaseDirectory: databaseDirectory))
    }

    /// The path of the database file the SQLite store keeps in `directory`.
    public static func fullDatabasePathForDirectory(_ directory: WTF.String) -> WTF.String {
        IDBDatabaseFiles.fullDatabasePath(forDirectory: directory)
    }

    /// False when the file does not open, has no metadata, or has version 0.
    public static func databaseNameAndVersionFromFile(_ path: WTF.String, _ name: inout WTF.String, _ version: inout UInt64) -> Bool {
        guard let (fileName, fileVersion) = IDBDatabaseFiles.nameAndVersion(fromFile: path) else {
            return false
        }
        name = fileName
        version = fileVersion
        return true
    }

    /// The bytes the databases in `directory` take on disk.
    public static func databasesSizeForDirectory(_ directory: WTF.String) -> UInt64 {
        IDBDatabaseFiles.databasesSize(forDirectory: directory)
    }

    /// Reads the database's info into `info`, creating the database where it has none.
    public func getOrEstablishDatabaseInfo(_ info: inout WebCore.IDBDatabaseInfo) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, info) = store.getOrEstablishDatabaseInfo()
        return error
    }

    /// The version of the database the store has open.
    public func databaseVersion() -> UInt64 {
        store.databaseVersion()
    }

    /// Starts the transaction `info` describes.
    public func beginTransaction(_ info: WebCore.IDBTransactionInfo) -> WebCore.IDBError {
        store.beginTransaction(info)
    }

    /// Aborts `transaction`, undoing its writes.
    public func abortTransaction(_ transaction: WebCore.IDBResourceIdentifier) -> WebCore.IDBError {
        store.abortTransaction(transaction)
    }

    /// Commits `transaction`.
    public func commitTransaction(_ transaction: WebCore.IDBResourceIdentifier) -> WebCore.IDBError {
        store.commitTransaction(transaction)
    }

    /// Creates the object store `info` describes.
    public func createObjectStore(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ info: WebCore.IDBObjectStoreInfo
    ) -> WebCore.IDBError {
        store.createObjectStore(transaction, info)
    }

    /// Deletes the object store and its records.
    public func deleteObjectStore(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier
    ) -> WebCore.IDBError {
        store.deleteObjectStore(transaction, objectStore)
    }

    /// Renames the object store to `newName`.
    public func renameObjectStore(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ newName: WTF.String
    ) -> WebCore.IDBError {
        store.renameObjectStore(transaction, objectStore, newName: newName)
    }

    /// Deletes every record of the object store.
    public func clearObjectStore(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier
    ) -> WebCore.IDBError {
        store.clearObjectStore(transaction, objectStore)
    }

    /// Deletes the index and its records.
    public func deleteIndex(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ index: WebCore.IDBIndexIdentifier
    ) -> WebCore.IDBError {
        store.deleteIndex(transaction, objectStore, index)
    }

    /// Renames the index to `newName`.
    public func renameIndex(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ index: WebCore.IDBIndexIdentifier,
        _ newName: WTF.String
    ) -> WebCore.IDBError {
        store.renameIndex(transaction, objectStore, index, newName: newName)
    }

    /// Deletes the object store's records in `range`.
    public func deleteRange(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ range: WebCore.IDBKeyRangeData
    ) -> WebCore.IDBError {
        store.deleteRange(transaction, objectStore, range)
    }

    /// Writes `value` at `key`, replacing a record there, with its index keys.
    public func overwriteRecord(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStoreInfo: WebCore.IDBObjectStoreInfo,
        _ key: WebCore.IDBKeyData,
        _ indexKeys: WebCore.IndexIDToIndexKeyMap,
        _ value: WebCore.IDBValue
    ) -> WebCore.IDBError {
        store.overwriteRecord(transaction, objectStoreInfo, key, indexKeys, value)
    }

    /// Reads into `getResult` the object store's first record in `range`.
    public func getRecord(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ range: WebCore.IDBKeyRangeData,
        _ type: WebCore.IDBGetRecordDataType,
        _ getResult: inout WebCore.IDBGetResult
    ) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, getResult) = store.getRecord(transaction, objectStore, range, type)
        return error
    }

    /// Reads into `getResult` the records `data` selects.
    public func getAllRecords(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ data: WebCore.IDBGetAllRecordsData,
        _ getResult: inout WebCore.IDBGetAllResult
    ) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, getResult) = store.getAllRecords(transaction, data)
        return error
    }

    /// Reads into `getResult` the index's first record in `range`.
    public func getIndexRecord(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ index: WebCore.IDBIndexIdentifier,
        _ type: WebCore.IndexedDB.IndexRecordType,
        _ range: WebCore.IDBKeyRangeData,
        _ getResult: inout WebCore.IDBGetResult
    ) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, getResult) = store.getIndexRecord(transaction, objectStore, index, type, range)
        return error
    }

    /// The count of the object store's records in `range`.
    public func getCount(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ range: WebCore.IDBKeyRangeData,
        _ count: inout UInt64
    ) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, count) = store.getCount(transaction, objectStore, nil, range)
        return error
    }

    /// The count of the index's records in `range`.
    public func getIndexCount(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier,
        _ index: WebCore.IDBIndexIdentifier,
        _ range: WebCore.IDBKeyRangeData,
        _ count: inout UInt64
    ) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, count) = store.getCount(transaction, objectStore, index, range)
        return error
    }

    /// Opens the cursor `info` describes, with its first record in `getResult`.
    public func openCursor(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ info: WebCore.IDBCursorInfo,
        _ getResult: inout WebCore.IDBGetResult
    ) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, getResult) = store.openCursor(transaction, info)
        return error
    }

    /// Moves the cursor as `data` asks, with the record it reaches in `getResult`.
    public func iterateCursor(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ cursor: WebCore.IDBResourceIdentifier,
        _ data: WebCore.IDBIterateCursorData,
        _ getResult: inout WebCore.IDBGetResult
    ) -> WebCore.IDBError {
        let error: WebCore.IDBError
        (error, getResult) = store.iterateCursor(transaction, cursor, data)
        return error
    }

    /// Adds the index `info` describes, indexing the records the object store has.
    public func addIndex(_ transaction: WebCore.IDBResourceIdentifier, _ info: WebCore.IDBIndexInfo) -> WebCore.IDBError {
        store.addIndex(transaction, info)
    }

    /// `recordID` is the record's row in the SQLite store when `hasRecordID`; the store in memory ignores both.
    public func updateIndexRecordsWithIndexKey(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ info: WebCore.IDBIndexInfo,
        _ key: WebCore.IDBKeyData,
        _ indexKey: WebCore.IndexKey,
        _ hasRecordID: Bool,
        _ recordID: Int64
    ) -> WebCore.IDBError {
        store.updateIndexRecordsWithIndexKey(transaction, info, key, indexKey, recordID: hasRecordID ? recordID : nil)
    }

    /// The object store's records, or the error that ended reading them, in the order the store visits them.
    public func objectStoreRecords(
        _ transaction: WebCore.IDBResourceIdentifier,
        _ objectStore: WebCore.IDBObjectStoreIdentifier
    ) -> TestIDBObjectStoreRecords {
        var records: [IDBObjectStoreRecordOrError] = []
        store.forEachObjectStoreRecord(transaction, objectStore) { records.append($0) }
        return TestIDBObjectStoreRecords(records)
    }

    /// Whether the store has the object store.
    public func hasObjectStore(_ objectStore: WebCore.IDBObjectStoreIdentifier) -> Bool {
        store.infoForObjectStore(objectStore) != nil
    }

    /// The info of an object store the store has.
    public func infoForObjectStore(_ objectStore: WebCore.IDBObjectStoreIdentifier) -> WebCore.IDBObjectStoreInfo {
        guard let info = store.infoForObjectStore(objectStore) else {
            preconditionFailure("No such object store")
        }
        return info
    }

    /// Closes the store's database.
    public func close() {
        store.close()
    }
}

/// What `TestIDBBackingStore.objectStoreRecords` read: each entry a record or an error.
public final class TestIDBObjectStoreRecords {
    private let records: [IDBObjectStoreRecordOrError]

    fileprivate init(_ records: [IDBObjectStoreRecordOrError]) {
        self.records = records
    }

    /// The number of entries.
    public func size() -> Int {
        records.count
    }

    /// A null error for an entry that is a record.
    public func error(_ index: Int) -> WebCore.IDBError {
        guard case .error(let error) = records[index] else {
            return WebCore.makeIDBServerNoError()
        }
        return error
    }

    /// The key of the record at `index`.
    public func key(_ index: Int) -> WebCore.IDBKeyData {
        guard case .record(let record) = records[index] else {
            preconditionFailure("Not a record")
        }
        return record.key
    }

    /// The value of the record at `index`.
    public func value(_ index: Int) -> WebCore.IDBValue {
        guard case .record(let record) = records[index] else {
            preconditionFailure("Not a record")
        }
        return record.value
    }

    /// Whether the store gave the record's row: the SQLite store does, the store in memory does not.
    public func hasRecordID(_ index: Int) -> Bool {
        guard case .record(let record) = records[index] else {
            preconditionFailure("Not a record")
        }
        return record.recordID != nil
    }

    /// The record's row in the SQLite store, or 0 where the store gave none.
    public func recordID(_ index: Int) -> Int64 {
        guard case .record(let record) = records[index] else {
            preconditionFailure("Not a record")
        }
        return record.recordID ?? 0
    }
}
