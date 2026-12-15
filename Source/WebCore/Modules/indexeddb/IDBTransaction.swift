// Copyright (C) 2015-2025 Apple Inc. All rights reserved.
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

// Swift operators import every visible C++ operator of the same name; these modules define reference types that some of
// those operators take, so they are imported for the operator lookup to resolve (rdar://192229293).
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
internal import Synchronization
internal import WebCore_Private.Core.DOMException
internal import WebCore_Private.Core.ExceptionCode
internal import WebCore_Private.Core.ExceptionOr
internal import WebCore_Private.Core.IDBConnectionProxy
internal import WebCore_Private.Core.IDBCursor
internal import WebCore_Private.Core.IDBCursorInfo
internal import WebCore_Private.Core.IDBError
internal import WebCore_Private.Core.IDBGetAllRecordsData
internal import WebCore_Private.Core.IDBGetRecordData
internal import WebCore_Private.Core.IDBIndex
internal import WebCore_Private.Core.IDBIndexIdentifier
internal import WebCore_Private.Core.IDBIndexInfo
internal import WebCore_Private.Core.IDBIterateCursorData
internal import WebCore_Private.Core.IDBKeyRangeData
internal import WebCore_Private.Core.IDBObjectStore
internal import WebCore_Private.Core.IDBObjectStoreIdentifier
internal import WebCore_Private.Core.IDBObjectStoreInfo
internal import WebCore_Private.Core.IDBRequest
internal import WebCore_Private.Core.IDBResultData
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.Logging
internal import WebCore_Private.Core.ScriptExecutionContext
internal import WebCore_Private.Core.TransactionOperation
internal import wtf

extension WebCore.IDBTransaction {
    /// Aborts the transaction with `error` as its error, unless it is already finishing.
    @cxx
    @implementation
    public func abortDueToFailedRequest(_ error: WebCore.DOMException) {
        logIndexedDB("IDBTransaction::abortDueToFailedRequest")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if isFinishedOrFinishing() {
            return
        }

        m_domError = .init(error)
        abortInternal()
    }

    /// Aborts the transaction; an `InvalidStateError` once it is finishing or finished.
    @cxx
    @implementation
    public func abort() -> WebCore.IDBVoidResult {
        logIndexedDB("IDBTransaction::abort")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if isFinishedOrFinishing() {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'abort' on 'IDBTransaction': The transaction is inactive or finished.")
                )
            )
        }

        abortInternal()

        return .init()
    }

    /// Called once the request's event has been dispatched, so the next completed operation can be delivered.
    @cxx
    @implementation
    public func finishedDispatchEventForRequest(_ request: WebCore.IDBRequest) {
        if isFinished() {
            return
        }

        // FIXME: Assert that request is m_currentlyCompletingRequest, if there is one, once Swift compares foreign references by identity.
        // A count of request results, which never nears 2^64.
        m_handledRequestResultsCount &+= 1
        m_currentlyCompletingRequest = .init()
        handleOperationsCompletedOnServer()
    }

    /// Commits the transaction; an `InvalidStateError` when it is not active.
    @cxx
    @implementation
    public func commit() -> WebCore.IDBVoidResult {
        logIndexedDB("IDBTransaction::commit")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if !isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'commit' on 'IDBTransaction': The transaction is inactive.")
                )
            )
        }

        if let request = m_currentlyCompletingRequest.get(), request.willAbortTransactionAfterDispatchingEvent() {
            return .init()
        }

        commitInternal()

        return .init()
    }

    /// Marks the transaction as finished.
    @cxx
    @implementation
    public func finishAbortOrCommit() {
        assert(m_state != .Finished)

        m_state = .Finished
    }

    /// Called when the server has aborted the transaction.
    @cxx
    @implementation
    public func didAbort(_ error: WebCore.IDBError) {
        logIndexedDB("IDBTransaction::didAbort")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_state == .Finished {
            return
        }

        notifyDidAbort(error)

        finishAbortOrCommit()
    }

    /// Asks the server to establish the transaction.
    @cxx
    @implementation
    public func establishOnServer() {
        logIndexedDB("IDBTransaction::establishOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        connectionProxy().establishTransaction(self)
    }

    /// Makes the transaction active, unless it is finishing or finished.
    @cxx
    @implementation
    public func activate() {
        if isFinishedOrFinishing() {
            return
        }

        m_state = .Active
    }

    /// Makes an active transaction inactive, and commits it if nothing is left to do.
    @cxx
    @implementation
    public func deactivate() {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        if m_state == .Active {
            m_state = .Inactive
        }

        autoCommit()
    }

    /// Asks the server to count the records in `keyRange`.
    @cxx
    @implementation
    public func getCountOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ keyRange: WebCore.IDBKeyRangeData
    ) {
        logIndexedDB("IDBTransaction::getCountOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        connectionProxy().getCount(operation, keyRange)
    }

    /// Asks the server to create the object store `info` describes.
    @cxx
    @implementation
    public func createObjectStoreOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ info: WebCore.IDBObjectStoreInfo
    ) {
        logIndexedDB("IDBTransaction::createObjectStoreOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(isVersionChange())

        connectionProxy().createObjectStore(operation, info)
    }

    /// Asks the server to rename an object store to `newName`.
    @cxx
    @implementation
    public func renameObjectStoreOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ objectStoreIdentifier: WebCore.IDBObjectStoreIdentifier,
        _ newName: WTF.String
    ) {
        logIndexedDB("IDBTransaction::renameObjectStoreOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(isVersionChange())

        connectionProxy().renameObjectStore(operation, objectStoreIdentifier, newName)
    }

    /// Asks the server to create the index `info` describes.
    @cxx
    @implementation
    public func createIndexOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ info: WebCore.IDBIndexInfo
    ) {
        logIndexedDB("IDBTransaction::createIndexOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(isVersionChange())

        operation.setNextRequestCanGoToServer(false)
        connectionProxy().createIndex(operation, info)
    }

    /// Asks the server to rename an index to `newName`.
    @cxx
    @implementation
    public func renameIndexOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ objectStoreIdentifier: WebCore.IDBObjectStoreIdentifier,
        _ indexIdentifier: WebCore.IDBIndexIdentifier,
        _ newName: WTF.String
    ) {
        logIndexedDB("IDBTransaction::renameIndexOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(isVersionChange())

        connectionProxy().renameIndex(operation, objectStoreIdentifier, indexIdentifier, newName)
    }

    /// Asks the server to open the cursor `info` describes.
    @cxx
    @implementation
    public func openCursorOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ info: WebCore.IDBCursorInfo
    ) {
        logIndexedDB("IDBTransaction::openCursorOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        connectionProxy().openCursor(operation, info)
    }

    /// Asks the server for the records or keys `getAllRecordsData` selects.
    @cxx
    @implementation
    public func getAllRecordsOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ getAllRecordsData: WebCore.IDBGetAllRecordsData
    ) {
        logIndexedDB("IDBTransaction::getAllRecordsOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        connectionProxy().getAllRecords(operation, getAllRecordsData)
    }

    /// Asks the server for the record or key `getRecordData` selects.
    @cxx
    @implementation
    public func getRecordOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ getRecordData: WebCore.IDBGetRecordData
    ) {
        logIndexedDB("IDBTransaction::getRecordOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        connectionProxy().getRecord(operation, getRecordData)
    }

    /// Asks the server to delete the records in `keyRange`.
    @cxx
    @implementation
    public func deleteRecordOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ keyRange: WebCore.IDBKeyRangeData
    ) {
        logIndexedDB("IDBTransaction::deleteRecordOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        connectionProxy().deleteRecord(operation, keyRange)
    }

    /// Asks the server to delete every record of an object store.
    @cxx
    @implementation
    public func clearObjectStoreOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ objectStoreIdentifier: WebCore.IDBObjectStoreIdentifier
    ) {
        logIndexedDB("IDBTransaction::clearObjectStoreOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        connectionProxy().clearObjectStore(operation, objectStoreIdentifier)
    }

    /// Asks the server to delete the object store named `objectStoreName`.
    @cxx
    @implementation
    public func deleteObjectStoreOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ objectStoreName: WTF.String
    ) {
        logIndexedDB("IDBTransaction::deleteObjectStoreOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(isVersionChange())

        connectionProxy().deleteObjectStore(operation, objectStoreName)
    }

    /// Asks the server to delete the index named `indexName`.
    @cxx
    @implementation
    public func deleteIndexOnServer(
        _ operation: WebCore.IDBClient.TransactionOperation,
        _ objectStoreIdentifier: WebCore.IDBObjectStoreIdentifier,
        _ indexName: WTF.String
    ) {
        logIndexedDB("IDBTransaction::deleteIndexOnServer")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(isVersionChange())

        connectionProxy().deleteIndex(operation, objectStoreIdentifier, indexName)
    }
}

/// The Swift closures of one transaction operation, which the operation owns through its token in the table.
private final class TransactionOperationClosures {
    let perform: (WebCore.IDBClient.TransactionOperation) -> Void
    let complete: ((WebCore.IDBResultData) -> Void)?

    init(
        perform: @escaping (WebCore.IDBClient.TransactionOperation) -> Void,
        complete: ((WebCore.IDBResultData) -> Void)?
    ) {
        self.perform = perform
        self.complete = complete
    }
}

/// Every live operation's closures by token, under one lock: makeOperation adds the entry and the operation's destruction,
/// which can run on the thread of the last reference to the operation, removes it.
///
/// Every region under the lock is map operations only: a closure runs, and is released, after the lock is released.
private final class TransactionOperationTable: @unchecked Sendable {
    private let lock = Mutex<Void>(())
    private var entries: [UInt64: TransactionOperationClosures] = [:]
    private var nextToken: UInt64 = 1

    func add(_ closures: TransactionOperationClosures) -> UInt64 {
        lock.withLock { _ in
            let token = nextToken
            nextToken += 1
            entries[token] = closures
            return token
        }
    }

    func closures(of token: UInt64) -> TransactionOperationClosures? {
        lock.withLock { _ in entries[token] }
    }

    func remove(_ token: UInt64) -> TransactionOperationClosures? {
        lock.withLock { _ in entries.removeValue(forKey: token) }
    }
}

private let transactionOperations = TransactionOperationTable()

extension WebCore.IDBTransaction {
    private static func closures(of token: UInt64) -> TransactionOperationClosures {
        // The operation holds its token until it has dropped both functions, and only then removes the entry.
        guard let closures = transactionOperations.closures(of: token) else {
            fatalError("TransactionOperation has no closures")
        }
        return closures
    }

    /// Runs the perform closure of the operation with `token`, outside the table's lock.
    @cxx
    @implementation
    public static func performOperation(_ token: UInt64, _ operation: WebCore.IDBClient.TransactionOperation) {
        closures(of: token).perform(operation)
    }

    /// Runs the complete closure of the operation with `token`, outside the table's lock.
    @cxx
    @implementation
    public static func completeOperation(_ token: UInt64, _ result: WebCore.IDBResultData) {
        closures(of: token).complete?(result)
    }

    /// Removes the closures of the operation with `token`, which are released after the table's lock; the operation calls it once.
    @cxx
    @implementation
    public static func destroyOperation(_ token: UInt64) {
        let closures = transactionOperations.remove(token)
        assert(closures != nil)
    }

    /// Makes an operation of this transaction, for `request` if it has one, that runs `perform` to send it and
    /// `complete` with its result.
    private func makeOperation(
        _ request: WebCore.IDBRequest?,
        complete: ((WebCore.IDBResultData) -> Void)?,
        perform: @escaping (WebCore.IDBClient.TransactionOperation) -> Void
    ) -> WebCore.IDBClient.TransactionOperationRef {
        let token = transactionOperations.add(TransactionOperationClosures(perform: perform, complete: complete))
        let hasComplete = complete != nil
        // The operation owns the token and calls destroyOperation once, when it has dropped both of its functions.
        return WebCore.IDBClient.createTransactionOperation(self, request, hasComplete, token)
    }

    /// The script execution context of a transaction that makes a request, which it has while it is active.
    private var requestContext: WebCore.ScriptExecutionContext {
        guard let context = scriptExecutionContext() else {
            preconditionFailure("An active transaction has a script execution context.")
        }
        return context
    }

    /// The identifier of `objectStore`.
    private func identifier(of objectStore: WebCore.IDBObjectStore) -> WebCore.IDBObjectStoreIdentifier {
        // The object store is borrowed for the read, and the identifier is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe objectStore.info().pointee.identifier()
        #else
        unsafe objectStore.__infoUnsafe().pointee.identifier()
        #endif
    }

    /// The identifiers of `index` and of its object store.
    private func identifiers(of index: WebCore.IDBIndex) -> (WebCore.IDBObjectStoreIdentifier, WebCore.IDBIndexIdentifier) {
        // The index is borrowed for the reads, and the identifiers are copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        let objectStoreIdentifier = unsafe index.info().pointee.objectStoreIdentifier()
        let indexIdentifier = unsafe index.info().pointee.identifier()
        #else
        let objectStoreIdentifier = unsafe index.__infoUnsafe().pointee.objectStoreIdentifier()
        let indexIdentifier = unsafe index.__infoUnsafe().pointee.identifier()
        #endif
        return (objectStoreIdentifier, indexIdentifier)
    }

    /// Logs an operation the transaction schedules.
    private func logOperation(_ description: Swift.String, _ objectStoreIdentifier: WebCore.IDBObjectStoreIdentifier) {
        logIndexedDB(WebCore.LogChannel.IndexedDBOperations()) { stream in
            stream.appendUTF8(description.utf8.span)
            stream.appendUTF8(" under object store ".utf8.span)
            stream.append(objectStoreIdentifier.toUInt64())
        }
    }

    /// Asks the server to count the records of `objectStore` in `range`.
    @cxx
    @implementation
    public func requestCount(_ objectStore: WebCore.IDBObjectStore, _ range: WebCore.IDBKeyRangeData) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestCount (IDBObjectStore)")
        assert(isActive())
        assert(!range.isNull())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.create(requestContext, objectStore, self)
        addRequest(request.get())

        logOperation("IDB object store count operation", identifier(of: objectStore))
        scheduleCount(request.get(), range)
        return request
    }

    /// Asks the server to count the records of `index` in `range`.
    @cxx
    @implementation
    public func requestCount(_ index: WebCore.IDBIndex, _ range: WebCore.IDBKeyRangeData) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestCount (IDBIndex)")
        assert(isActive())
        assert(!range.isNull())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.create(requestContext, index, self)
        addRequest(request.get())

        logOperation("IDB index count operation", identifiers(of: index).0)
        scheduleCount(request.get(), range)
        return request
    }

    /// Schedules the count operation of `request`.
    private func scheduleCount(_ request: WebCore.IDBRequest, _ range: borrowing WebCore.IDBKeyRangeData) {
        let range = range.isolatedCopy()
        scheduleOperation(
            consuming: makeOperation(
                request,
                complete: { result in
                    self.didGetCountOnServer(request, result)
                },
                perform: { operation in
                    self.getCountOnServer(operation, range)
                }
            ),
            .No
        )
    }

    /// Sets the request's result to the count the server returned.
    private func didGetCountOnServer(_ request: WebCore.IDBRequest, _ resultData: WebCore.IDBResultData) {
        logIndexedDB("IDBTransaction::didGetCountOnServer")

        request.setResult(resultData.resultInteger())
        completeNoncursorRequest(request, resultData)
    }

    /// Asks the server to delete the records of `objectStore` in `range`.
    @cxx
    @implementation
    public func requestDeleteRecord(_ objectStore: WebCore.IDBObjectStore, _ range: WebCore.IDBKeyRangeData) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestDeleteRecord")
        assert(isActive())
        assert(!range.isNull())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.create(requestContext, objectStore, self)
        addRequest(request.get())

        logOperation("IDB delete record operation", identifier(of: objectStore))
        let range = range.isolatedCopy()
        let requestObject = request.get()
        scheduleOperation(
            consuming: makeOperation(
                requestObject,
                complete: { result in
                    self.didDeleteRecordOnServer(requestObject, result)
                },
                perform: { operation in
                    self.deleteRecordOnServer(operation, range)
                }
            ),
            .Yes
        )
        return request
    }

    /// Sets the request's result to undefined once the server has deleted the records.
    private func didDeleteRecordOnServer(_ request: WebCore.IDBRequest, _ resultData: WebCore.IDBResultData) {
        logIndexedDB("IDBTransaction::didDeleteRecordOnServer")

        request.setResultToUndefined()
        completeNoncursorRequest(request, resultData)
    }

    /// Asks the server to delete every record of `objectStore`.
    @cxx
    @implementation
    public func requestClearObjectStore(_ objectStore: WebCore.IDBObjectStore) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestClearObjectStore")
        assert(isActive())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.create(requestContext, objectStore, self)
        addRequest(request.get())

        let objectStoreIdentifier = identifier(of: objectStore)

        logOperation("IDB clear object store operation", objectStoreIdentifier)
        let requestObject = request.get()
        scheduleOperation(
            consuming: makeOperation(
                requestObject,
                complete: { result in
                    self.didClearObjectStoreOnServer(requestObject, result)
                },
                perform: { operation in
                    self.clearObjectStoreOnServer(operation, objectStoreIdentifier)
                }
            ),
            .Yes
        )
        return request
    }

    /// Sets the request's result to undefined once the server has cleared the object store.
    private func didClearObjectStoreOnServer(_ request: WebCore.IDBRequest, _ resultData: WebCore.IDBResultData) {
        logIndexedDB("IDBTransaction::didClearObjectStoreOnServer")

        request.setResultToUndefined()
        completeNoncursorRequest(request, resultData)
    }

    /// Asks the server for the record or key of `objectStore` that `getRecordData` selects.
    @cxx
    @implementation
    public func requestGetRecord(
        _ objectStore: WebCore.IDBObjectStore,
        _ getRecordData: WebCore.IDBGetRecordData
    ) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestGetRecord")
        assert(isActive())
        assert(!getRecordData.keyRangeData.isNull())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let type: WebCore.IndexedDB.ObjectStoreRecordType = getRecordData.type == .KeyAndValue ? .ValueOnly : .KeyOnly

        let request = WebCore.IDBRequest.createObjectStoreGet(requestContext, objectStore, type, self)
        addRequest(request.get())

        logOperation("IDB get record operation", identifier(of: objectStore))
        scheduleGetRecord(request.get(), getRecordData)
        return request
    }

    /// Asks the server for the value of the record of `index` in `range`.
    @cxx
    @implementation
    public func requestGetValue(_ index: WebCore.IDBIndex, _ range: WebCore.IDBKeyRangeData) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestGetValue")

        return requestIndexRecord(index, .Value, range)
    }

    /// Asks the server for the primary key of the record of `index` in `range`.
    @cxx
    @implementation
    public func requestGetKey(_ index: WebCore.IDBIndex, _ range: WebCore.IDBKeyRangeData) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestGetValue")

        return requestIndexRecord(index, .Key, range)
    }

    /// Asks the server for the record of `index` in `range`, its value or its key as `type` says.
    private func requestIndexRecord(
        _ index: WebCore.IDBIndex,
        _ type: WebCore.IndexedDB.IndexRecordType,
        _ range: WebCore.IDBKeyRangeData
    ) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestGetValue")
        assert(isActive())
        assert(!range.isNull())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.createIndexGet(requestContext, index, type, self)
        addRequest(request.get())

        logOperation("IDB get index record operation", identifiers(of: index).0)
        scheduleGetRecord(request.get(), WebCore.IDBGetRecordData(keyRangeData: range, type: .KeyAndValue))
        return request
    }

    /// Schedules the get operation of `request`.
    private func scheduleGetRecord(_ request: WebCore.IDBRequest, _ getRecordData: borrowing WebCore.IDBGetRecordData) {
        let getRecordData = getRecordData.isolatedCopy()
        scheduleOperation(
            consuming: makeOperation(
                request,
                complete: { result in
                    self.didGetRecordOnServer(request, result)
                },
                perform: { operation in
                    self.getRecordOnServer(operation, getRecordData)
                }
            ),
            .No
        )
    }

    /// Asks the server for the records or keys of `objectStore` in `keyRangeData`.
    @cxx
    @implementation
    public func requestGetAllObjectStoreRecords(
        _ objectStore: WebCore.IDBObjectStore,
        _ keyRangeData: WebCore.IDBKeyRangeData,
        _ getAllType: WebCore.IndexedDB.GetAllType,
        _ count: WebCore.IDBOptionalCount,
        _ cursorDirection: WebCore.IndexedDB.CursorDirection
    ) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestGetAllObjectStoreRecords")
        assert(isActive())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.create(requestContext, objectStore, self)
        addRequest(request.get())

        let getAllRecordsData = WebCore.IDBGetAllRecordsData(
            keyRangeData: keyRangeData,
            getAllType: getAllType,
            count: count,
            cursorDirection: cursorDirection,
            objectStoreIdentifier: identifier(of: objectStore),
            indexIdentifier: .init()
        )

        logOperation("IDB get all object store records operation", getAllRecordsData.objectStoreIdentifier)
        scheduleGetAllRecords(request.get(), getAllRecordsData)
        return request
    }

    /// Asks the server for the records or keys of `index` in `keyRangeData`.
    @cxx
    @implementation
    public func requestGetAllIndexRecords(
        _ index: WebCore.IDBIndex,
        _ keyRangeData: WebCore.IDBKeyRangeData,
        _ getAllType: WebCore.IndexedDB.GetAllType,
        _ count: WebCore.IDBOptionalCount,
        _ cursorDirection: WebCore.IndexedDB.CursorDirection
    ) -> WebCore.IDBRequestRef {
        logIndexedDB("IDBTransaction::requestGetAllIndexRecords")
        assert(isActive())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.create(requestContext, index, self)
        addRequest(request.get())

        let (objectStoreIdentifier, indexIdentifier) = identifiers(of: index)
        let getAllRecordsData = WebCore.IDBGetAllRecordsData(
            keyRangeData: keyRangeData,
            getAllType: getAllType,
            count: count,
            cursorDirection: cursorDirection,
            objectStoreIdentifier: objectStoreIdentifier,
            indexIdentifier: .init(indexIdentifier)
        )

        logOperation("IDB get all index records operation", objectStoreIdentifier)
        scheduleGetAllRecords(request.get(), getAllRecordsData)
        return request
    }

    /// Schedules the get-all operation of `request`.
    private func scheduleGetAllRecords(_ request: WebCore.IDBRequest, _ getAllRecordsData: WebCore.IDBGetAllRecordsData) {
        let getAllRecordsData = getAllRecordsData.isolatedCopy()
        scheduleOperation(
            consuming: makeOperation(
                request,
                complete: { result in
                    self.didGetAllRecordsOnServer(request, result)
                },
                perform: { operation in
                    self.getAllRecordsOnServer(operation, getAllRecordsData)
                }
            ),
            .No
        )
    }

    /// Asks the server to open `cursor`, for a new request.
    @cxx
    @implementation
    public func doRequestOpenCursor(_ cursor: WebCore.IDBCursor) -> WebCore.IDBRequestRef {
        assert(isActive())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        let request = WebCore.IDBRequest.create(requestContext, cursor, self)
        let requestObject = request.get()
        addRequest(requestObject)
        addCursorRequest(requestObject)

        logIndexedDB(WebCore.LogChannel.IndexedDBOperations()) { stream in
            stream.appendUTF8("IDB open cursor operation".utf8.span)
        }
        let info = cursorInfo(of: cursor)
        scheduleOperation(
            consuming: makeOperation(
                requestObject,
                complete: { result in
                    self.completeCursorRequest(requestObject, result)
                },
                perform: { operation in
                    self.openCursorOnServer(operation, info)
                }
            ),
            .No
        )
        return request
    }

    /// An isolated copy of the description of `cursor`.
    private func cursorInfo(of cursor: WebCore.IDBCursor) -> WebCore.IDBCursorInfo {
        // The cursor is borrowed for the copy, which owns what it holds.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe cursor.info().pointee.isolatedCopy()
        #else
        unsafe cursor.__infoUnsafe().pointee.isolatedCopy()
        #endif
    }

    /// Delivers the result of opening or moving a cursor to its request.
    private func completeCursorRequest(_ request: WebCore.IDBRequest, _ result: WebCore.IDBResultData) {
        logIndexedDB("IDBTransaction::completeCursorRequest")
        assert(m_currentlyCompletingRequest.get() == nil)

        request.didOpenOrIterateCursor(result)

        if m_isStopped {
            // A count of request results, which never nears 2^64.
            m_handledRequestResultsCount &+= 1
            return
        }

        m_currentlyCompletingRequest = .init(request)
    }

    /// Asks the server to move `cursor` as `data` says.
    @cxx
    @implementation
    public func iterateCursor(_ cursor: WebCore.IDBCursor, _ data: WebCore.IDBIterateCursorData) {
        logIndexedDB("IDBTransaction::iterateCursor")
        assert(isActive())
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        guard let request = cursor.request() else {
            preconditionFailure("A cursor being iterated has a request")
        }

        addRequest(request)

        logIndexedDB(WebCore.LogChannel.IndexedDBOperations()) { stream in
            stream.appendUTF8("IDB iterate cursor operation".utf8.span)
        }
        let data = data.isolatedCopy()
        scheduleOperation(
            consuming: makeOperation(
                request,
                complete: { result in
                    self.completeCursorRequest(request, result)
                },
                perform: { operation in
                    self.iterateCursorOnServer(operation, data)
                }
            ),
            .No
        )
    }

    /// Asks the server to delete the index named `indexName` of an object store.
    @cxx
    @implementation
    public func deleteIndex(_ objectStoreIdentifier: WebCore.IDBObjectStoreIdentifier, _ indexName: WTF.String) {
        logIndexedDB("IDBTransaction::deleteIndex")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(isVersionChange())

        logIndexedDB(WebCore.LogChannel.IndexedDBOperations()) { stream in
            stream.appendUTF8("IDB delete index operation: ".utf8.span)
            stream.append(indexName)
            stream.appendUTF8(" (".utf8.span)
            stream.append(objectStoreIdentifier.toUInt64())
            stream.appendUTF8(")".utf8.span)
        }
        let indexName = indexName.isolatedCopy()
        scheduleOperation(
            consuming: makeOperation(
                nil,
                complete: { result in
                    self.didDeleteIndexOnServer(result)
                },
                perform: { operation in
                    self.deleteIndexOnServer(operation, objectStoreIdentifier, indexName)
                }
            ),
            .Yes
        )
    }

    /// Checks the server's answer to deleting an index.
    private func didDeleteIndexOnServer(_ resultData: WebCore.IDBResultData) {
        logIndexedDB("IDBTransaction::didDeleteIndexOnServer")
        assert(resultData.type() == .DeleteIndexSuccess || resultData.type() == .Error)
    }
}
