// Copyright (C) 2021-2025 Apple Inc. All rights reserved.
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

@_spi(IDBServer) internal import WebCore
internal import WebCore_Private
internal import WebKit_Internal

// The network storage manager's IndexedDB message handlers, each called by its C++ handler with the manager's registry.

// MARK: Lookups of the identifiers that came from the web process

extension IDBTransactionLookup {
    fileprivate var isInvalidMessage: Bool {
        if case .invalidMessage = self { true } else { false }
    }
}

extension IDBDatabaseConnectionLookup {
    fileprivate var isInvalidMessage: Bool {
        if case .invalidMessage = self { true } else { false }
    }
}

// An invalid message is marked on its connection, and the lookup finds nothing.
private func checkingMessage<T>(on connection: IPC.Connection, _ body: () throws(InvalidMessage) -> T?) -> T? {
    do {
        return try body()
    } catch {
        markMessageInvalid(error, on: connection)
        return nil
    }
}

private func checkingMessage(on connection: IPC.Connection, _ body: () throws(InvalidMessage) -> Void) {
    do {
        try body()
    } catch {
        markMessageInvalid(error, on: connection)
    }
}

/// The client connection a request names, made with its endpoint on first use; the endpoint must send on this IPC
/// connection.
#if hasFeature(Embedded)
@_expose(!Cxx)
#else
@_expose(Cxx)
#endif
func idbEnsureConnectionToClient(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ requestIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ networkStorageManager: WebKit.NetworkStorageManager
) -> WebCore.IDBConnectionIdentifier? {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) -> WebCore.IDBConnectionIdentifier? in
        let identifier = Optional(fromCxx: requestIdentifier.connectionIdentifier())
        try messageCheck("the request names its client connection") { identifier != nil }
        guard let identifier else {
            return nil
        }

        let ipcConnectionIdentifier = ipcConnection.uniqueID().toUInt64()
        guard let endpointConnection = registry.endpointIPCConnection(identifier) else {
            let holder = WebKit.IDBStorageEndpointHolder.create(ipcConnection.uniqueID(), identifier, networkStorageManager)
            registry.addEndpoint(holder.ptr(), ipcConnection: ipcConnectionIdentifier, identifier: identifier)
            return identifier
        }

        try messageCheck("the client connection's endpoint sends on this connection") {
            endpointConnection == ipcConnectionIdentifier
        }
        return identifier
    }
}

private func databaseConnectionRoute(
    _ registry: IDBStorageRegistry,
    _ identifier: WebCore.IDBDatabaseConnectionIdentifier,
    _ ipcConnection: IPC.Connection
) throws(InvalidMessage) -> IDBDatabaseConnectionRoute? {
    let lookup = registry.connection(identifier, ipc: ipcConnection.uniqueID().toUInt64())
    try messageCheck("the database connection's client sends on this connection") { !lookup.isInvalidMessage }
    guard case .found(let route) = lookup else {
        return nil
    }
    return route
}

private func transactionRoute(
    _ registry: IDBStorageRegistry,
    _ identifier: WebCore.IDBResourceIdentifier,
    _ ipcConnection: IPC.Connection
) throws(InvalidMessage) -> IDBTransactionRoute? {
    let lookup = registry.transaction(identifier, ipc: ipcConnection.uniqueID().toUInt64())
    try messageCheck("the transaction's client sends on this connection") { !lookup.isInvalidMessage }
    guard case .found(let route) = lookup else {
        return nil
    }
    return route
}

private func requestTransaction(
    _ registry: IDBStorageRegistry,
    _ requestData: WebCore.IDBRequestData,
    _ ipcConnection: IPC.Connection
) throws(InvalidMessage) -> IDBTransactionRoute? {
    try transactionRoute(registry, requestData.transactionIdentifier(), ipcConnection)
}

#if hasFeature(Embedded)
@_expose(!Cxx)
#else
@_expose(Cxx)
#endif
func idbDatabaseConnectionRoute(
    _ registry: IDBStorageRegistry,
    _ identifier: __owned WebCore.IDBDatabaseConnectionIdentifier,
    _ ipcConnection: IPC.Connection
) -> IDBDatabaseConnectionRoute? {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try databaseConnectionRoute(registry, identifier, ipcConnection)
    }
}

#if hasFeature(Embedded)
@_expose(!Cxx)
#else
@_expose(Cxx)
#endif
func idbTransactionRoute(
    _ registry: IDBStorageRegistry,
    _ identifier: __owned WebCore.IDBResourceIdentifier,
    _ ipcConnection: IPC.Connection
) -> IDBTransactionRoute? {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try transactionRoute(registry, identifier, ipcConnection)
    }
}

#if hasFeature(Embedded)
// Embedded Swift's C++ header has no swift::Optional, and a route is a struct it cannot copy: C++ holds a route or a lookup
// in a box, and an optional result is a Bool beside the value. The identifier idbEnsureConnectionToClient finds is the
// request's own.
@_expose(Cxx)
func idbEnsureConnectionToClientChecked(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ requestIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ networkStorageManager: WebKit.NetworkStorageManager
) -> Bool {
    idbEnsureConnectionToClient(registry, ipcConnection, requestIdentifier, networkStorageManager) != nil
}

/// The lookup finds nothing when it marked the message invalid.
@_expose(Cxx)
func idbDatabaseConnectionLookup(
    _ registry: IDBStorageRegistry,
    _ identifier: __owned WebCore.IDBDatabaseConnectionIdentifier,
    _ ipcConnection: IPC.Connection
) -> IDBDatabaseConnectionLookupBox {
    let route = checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try databaseConnectionRoute(registry, identifier, ipcConnection)
    }
    return IDBDatabaseConnectionLookupBox(route.map { .found($0) } ?? .notFound)
}

/// The lookup finds nothing when it marked the message invalid.
@_expose(Cxx)
func idbTransactionLookup(
    _ registry: IDBStorageRegistry,
    _ identifier: __owned WebCore.IDBResourceIdentifier,
    _ ipcConnection: IPC.Connection
) -> IDBTransactionLookupBox {
    let route = checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try transactionRoute(registry, identifier, ipcConnection)
    }
    return IDBTransactionLookupBox(route.map { .found($0) } ?? .notFound)
}
#endif

// MARK: Database connections

@_expose(Cxx)
func idbEstablishTransaction(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ databaseConnectionIdentifier: __owned WebCore.IDBDatabaseConnectionIdentifier,
    _ transactionInfo: __owned WebCore.IDBTransactionInfo
) {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        guard let databaseConnection = try databaseConnectionRoute(registry, databaseConnectionIdentifier, ipcConnection) else {
            return
        }

        // FIXME: consider converting this early return to MESSAGE_CHECK.
        if databaseConnection.isVersionChangeTransactionActive() {
            return
        }

        databaseConnection.establishTransaction(transactionInfo)
    }
}

@_expose(Cxx)
func idbDatabaseConnectionPendingClose(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ databaseConnectionIdentifier: __owned WebCore.IDBDatabaseConnectionIdentifier
) {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try databaseConnectionRoute(registry, databaseConnectionIdentifier, ipcConnection)?.connectionPendingCloseFromClient()
    }
}

@_expose(Cxx)
func idbAbortOpenAndUpgradeNeeded(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ databaseConnectionIdentifier: __owned WebCore.IDBDatabaseConnectionIdentifier,
    _ transactionIdentifier: __owned WebCore.IDBResourceIdentifier
) {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try transactionRoute(registry, transactionIdentifier, ipcConnection)?.abortWithoutCallback()
    }

    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try databaseConnectionRoute(registry, databaseConnectionIdentifier, ipcConnection)?.connectionClosedFromClient()
    }
}

@_expose(Cxx)
func idbAbortOpenWithoutTransaction(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ databaseConnectionIdentifier: __owned WebCore.IDBDatabaseConnectionIdentifier
) {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try databaseConnectionRoute(registry, databaseConnectionIdentifier, ipcConnection)?.connectionClosedFromClient()
    }
}

@_expose(Cxx)
func idbDidFireVersionChangeEvent(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ databaseConnectionIdentifier: __owned WebCore.IDBDatabaseConnectionIdentifier,
    _ requestIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ connectionClosed: WebCore.IndexedDB.ConnectionClosedOnBehalfOfServer
) {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        try databaseConnectionRoute(registry, databaseConnectionIdentifier, ipcConnection)?
            .didFireVersionChangeEvent(requestIdentifier, connectionClosed)
    }
}

@_expose(Cxx)
func idbDidFinishHandlingVersionChangeTransaction(
    _ registry: IDBStorageRegistry,
    _ ipcConnection: IPC.Connection,
    _ databaseConnectionIdentifier: __owned WebCore.IDBDatabaseConnectionIdentifier,
    _ transactionIdentifier: __owned WebCore.IDBResourceIdentifier
) {
    checkingMessage(on: ipcConnection) { () throws(InvalidMessage) in
        guard let databaseConnection = try databaseConnectionRoute(registry, databaseConnectionIdentifier, ipcConnection) else {
            return
        }

        guard databaseConnection.isVersionChangeTransactionFinishingOrFinished(transactionIdentifier) else {
            WebKit.LogChannel.IndexedDB().releaseLog
                .fault(
                    "NetworkStorageManager::didFinishHandlingVersionChangeTransaction: version change transaction \(transactionIdentifier.loggingString().description, privacy: .public) is not finishing or finished"
                )
            return
        }

        databaseConnection.didFinishHandlingVersionChange(transactionIdentifier)
    }
}

// MARK: Transactions

#if hasFeature(Embedded)
@_expose(!Cxx)
#else
@_expose(Cxx)
#endif
func idbDidGenerateIndexKeyForRecord(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ transactionIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ requestIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ indexInfo: __owned WebCore.IDBIndexInfo,
    _ key: __owned WebCore.IDBKeyData,
    _ indexKey: __owned WebCore.IndexKey,
    _ recordID: Int64?
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try transactionRoute(registry, transactionIdentifier, connection)?
            .didGenerateIndexKeyForRecord(requestIdentifier, indexInfo, key, indexKey, recordID)
    }
}

#if hasFeature(Embedded)
// Embedded Swift's C++ header has no swift::Optional, so C++ passes the record ID's presence beside it.
@_expose(Cxx)
func idbDidGenerateIndexKeyForRecord(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ transactionIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ requestIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ indexInfo: __owned WebCore.IDBIndexInfo,
    _ key: __owned WebCore.IDBKeyData,
    _ indexKey: __owned WebCore.IndexKey,
    _ hasRecordID: Bool,
    _ recordID: Int64
) {
    idbDidGenerateIndexKeyForRecord(
        registry,
        connection,
        transactionIdentifier,
        requestIdentifier,
        indexInfo,
        key,
        indexKey,
        hasRecordID ? recordID : nil
    )
}
#endif

@_expose(Cxx)
func idbAbortTransaction(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ transactionIdentifier: __owned WebCore.IDBResourceIdentifier
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try transactionRoute(registry, transactionIdentifier, connection)?.abort()
    }
}

@_expose(Cxx)
func idbCommitTransaction(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ transactionIdentifier: __owned WebCore.IDBResourceIdentifier,
    _ handledRequestResultsCount: UInt64
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try transactionRoute(registry, transactionIdentifier, connection)?.commit(handledRequestResultsCount)
    }
}

// The transaction a request runs in, which must be a version change transaction.
private func versionChangeTransaction(
    _ registry: IDBStorageRegistry,
    _ requestData: WebCore.IDBRequestData,
    _ connection: IPC.Connection
) throws(InvalidMessage) -> IDBTransactionRoute? {
    guard let transaction = try requestTransaction(registry, requestData, connection) else {
        return nil
    }

    try messageCheck("the transaction is a version change transaction") { transaction.isVersionChange() }
    return transaction
}

@_expose(Cxx)
func idbCreateObjectStore(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ objectStoreInfo: __owned WebCore.IDBObjectStoreInfo
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try versionChangeTransaction(registry, requestData, connection)?.createObjectStore(requestData, objectStoreInfo)
    }
}

@_expose(Cxx)
func idbDeleteObjectStore(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ objectStoreName: __owned WTF.String
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try versionChangeTransaction(registry, requestData, connection)?.deleteObjectStore(requestData, objectStoreName)
    }
}

@_expose(Cxx)
func idbRenameObjectStore(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ objectStoreIdentifier: __owned WebCore.IDBObjectStoreIdentifier,
    _ newName: __owned WTF.String
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try versionChangeTransaction(registry, requestData, connection)?.renameObjectStore(requestData, objectStoreIdentifier, newName)
    }
}

@_expose(Cxx)
func idbClearObjectStore(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ objectStoreIdentifier: __owned WebCore.IDBObjectStoreIdentifier
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try requestTransaction(registry, requestData, connection)?.clearObjectStore(requestData, objectStoreIdentifier)
    }
}

@_expose(Cxx)
func idbCreateIndex(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ indexInfo: __owned WebCore.IDBIndexInfo
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try messageCheck("the request has an identifier") { !requestData.requestIdentifier().isEmpty() }
        try versionChangeTransaction(registry, requestData, connection)?.createIndex(requestData, indexInfo)
    }
}

@_expose(Cxx)
func idbDeleteIndex(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ objectStoreIdentifier: __owned WebCore.IDBObjectStoreIdentifier,
    _ indexName: __owned WTF.String
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try versionChangeTransaction(registry, requestData, connection)?.deleteIndex(requestData, objectStoreIdentifier, indexName)
    }
}

@_expose(Cxx)
func idbRenameIndex(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ objectStoreIdentifier: __owned WebCore.IDBObjectStoreIdentifier,
    _ indexIdentifier: __owned WebCore.IDBIndexIdentifier,
    _ newName: __owned WTF.String
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try versionChangeTransaction(registry, requestData, connection)?
            .renameIndex(requestData, objectStoreIdentifier, indexIdentifier, newName)
    }
}

// MARK: Requests

@_expose(Cxx)
func idbGetRecord(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ getRecordData: __owned WebCore.IDBGetRecordData
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try requestTransaction(registry, requestData, connection)?.getRecord(requestData, getRecordData)
    }
}

@_expose(Cxx)
func idbGetAllRecords(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ getAllRecordsData: __owned WebCore.IDBGetAllRecordsData
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try requestTransaction(registry, requestData, connection)?.getAllRecords(requestData, getAllRecordsData)
    }
}

@_expose(Cxx)
func idbGetCount(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ keyRangeData: __owned WebCore.IDBKeyRangeData
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try requestTransaction(registry, requestData, connection)?.getCount(requestData, keyRangeData)
    }
}

@_expose(Cxx)
func idbDeleteRecord(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ keyRangeData: __owned WebCore.IDBKeyRangeData
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try requestTransaction(registry, requestData, connection)?.deleteRecord(requestData, keyRangeData)
    }
}

@_expose(Cxx)
func idbOpenCursor(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ cursorInfo: __owned WebCore.IDBCursorInfo
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try requestTransaction(registry, requestData, connection)?.openCursor(requestData, cursorInfo)
    }
}

@_expose(Cxx)
func idbIterateCursor(
    _ registry: IDBStorageRegistry,
    _ connection: IPC.Connection,
    _ requestData: __owned WebCore.IDBRequestData,
    _ cursorData: __owned WebCore.IDBIterateCursorData
) {
    checkingMessage(on: connection) { () throws(InvalidMessage) in
        try requestTransaction(registry, requestData, connection)?.iterateCursor(requestData, cursorData)
    }
}
