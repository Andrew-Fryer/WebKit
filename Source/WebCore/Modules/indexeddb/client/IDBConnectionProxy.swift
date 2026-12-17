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

// Swift operators import every visible C++ operator of the same name; these modules define reference types that some of
// those operators take, so they are imported for the operator lookup to resolve (rdar://192229293).
#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif
internal import Synchronization
internal import WebCore_Private.Core.IDBConnectionProxy
internal import WebCore_Private.Core.IDBDatabase
internal import WebCore_Private.Core.IDBDatabaseConnectionIdentifier
internal import WebCore_Private.Core.IDBDatabaseNameAndVersionRequest
internal import WebCore_Private.Core.IDBError
internal import WebCore_Private.Core.IDBIndexInfo
internal import WebCore_Private.Core.IDBKeyData
internal import WebCore_Private.Core.IDBKeyPath
internal import WebCore_Private.Core.IDBOpenDBRequest
internal import WebCore_Private.Core.IDBResourceIdentifier
internal import WebCore_Private.Core.IDBResultData
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.IDBValue
internal import WebCore_Private.Core.ScriptExecutionContext
internal import WebCore_Private.Core.TransactionOperation

/// A connection proxy's state, which the C++ object reaches by its key.
struct IDBConnectionProxyState: Sendable {
    let requests = IDBConnectionProxyRequestState()
    let transactions = IDBConnectionProxyTransactionState()
}

/// Every live proxy's state by key: a proxy's constructor adds its entry and its destructor removes it.
private let idbConnectionProxyStates = Mutex<[UInt64: IDBConnectionProxyState]>([:])
private let idbConnectionProxyNextStateKey = Atomic<UInt64>(1)

// Synchronous callbacks into a request, a transaction or the server always run after the proxy's locks are released.
// Cross-thread task posts for non-taken entries run under the lock so the map still holds a reference if the worker's
// context is already gone (avoiding a cross-thread last deref on the main thread).
extension WebCore.IDBClient.IDBConnectionProxy {
    private var state: IDBConnectionProxyState {
        // The constructor adds the entry and only the destructor removes it.
        guard let state = idbConnectionProxyStates.withLock({ $0[m_stateKey] }) else {
            fatalError("IDBConnectionProxy has no state")
        }
        return state
    }

    /// Adds a proxy's state to the table and returns its key; the constructor calls it.
    @cxx
    @implementation
    public static func createState() -> UInt64 {
        let key = idbConnectionProxyNextStateKey.add(1, ordering: .relaxed).oldValue
        idbConnectionProxyStates.withLock { $0[key] = IDBConnectionProxyState() }
        return key
    }

    /// Removes a proxy's state, which is released after the table's lock; the destructor calls it with its key.
    ///
    /// It is static so that no member runs, and no reference is taken, on an object that is being destroyed.
    @cxx
    @implementation
    public static func destroyState(_ key: UInt64) {
        let state = idbConnectionProxyStates.withLock { $0.removeValue(forKey: key) }
        assert(state != nil)
    }

    // MARK: Open and delete requests

    /// Records an open or delete request until the server answers it.
    @cxx
    @implementation
    public func addOpenDBRequest(_ request: WebCore.IDBOpenDBRequest, _ identifier: WebCore.IDBResourceIdentifier) {
        state.requests.withLock { $0.addOpenRequest(request, identifier) }
    }

    /// Delivers the result of opening a database.
    func didOpenDatabase(_ resultData: WebCore.IDBResultData) {
        completeOpenDBRequest(resultData)
    }

    /// Delivers the result of deleting a database.
    func didDeleteDatabase(_ resultData: WebCore.IDBResultData) {
        completeOpenDBRequest(resultData)
    }

    private func completeOpenDBRequest(_ resultData: WebCore.IDBResultData) {
        assert(WTF.isMainThread())
        let identifier = resultData.requestIdentifier()
        // The taken reference goes straight into a RefPtr that completeOpenDBRequest moves into the hand-off: no
        // reference of this thread's may outlive it (see completeOperation).
        var taken = WebCore.IDBClient.IDBConnectionProxyOpenRequest()
        state.requests.withLock { taken = .init($0.takeOpenRequest(identifier)) }
        completeOpenDBRequest(&taken, resultData)
    }

    /// Tells an open request that other connections block it.
    func notifyOpenDBRequestBlocked(_ requestIdentifier: WebCore.IDBResourceIdentifier, _ oldVersion: UInt64, _ newVersion: UInt64) {
        assert(WTF.isMainThread())
        var onThisThread: WebCore.IDBOpenDBRequest?
        state.requests.withLock { locked in
            guard let request = locked.openRequest(requestIdentifier) else {
                return
            }
            if Self.canAccessOriginThread(request) {
                onThisThread = request
                return
            }
            // Post while holding the lock so the map keeps a reference if the worker's context is already gone.
            Self.requestBlockedOnOriginThread(request, oldVersion, newVersion)
        }
        if let onThisThread {
            Self.requestBlockedOnOriginThread(onThisThread, oldVersion, newVersion)
        }
    }

    // MARK: Operations

    /// Records an operation until the server answers it.
    @cxx
    @implementation
    public func addActiveOperation(_ operation: WebCore.IDBClient.TransactionOperation, _ identifier: WebCore.IDBResourceIdentifier) {
        state.transactions.withLock { $0.addOperation(operation, identifier) }
    }

    /// Delivers an operation's result.
    func completeOperation(_ resultData: WebCore.IDBResultData) {
        let identifier = resultData.requestIdentifier()
        // The taken reference goes straight into a RefPtr, and completeTakenOnOriginThread moves it out. No
        // other reference of this thread's may outlive the hand-off: if one did, it could be the last when the
        // origin thread has already finished, and ~TransactionOperation would run on this thread.
        var taken = WebCore.IDBClient.IDBConnectionProxyActiveOperation()
        state.transactions.withLock { taken = .init($0.takeOperation(identifier)) }
        Self.completeTakenOnOriginThread(&taken, resultData)
    }

    /// Dispatches index key generation for an active operation under the transactions lock, so the map keeps
    /// a reference if the operation's context is already gone.
    @cxx
    @implementation
    public func dispatchGenerateIndexKeyForRecord(
        _ requestIdentifier: WebCore.IDBResourceIdentifier,
        _ indexInfo: WebCore.IDBIndexInfo,
        _ keyPath: WebCore.IDBClient.IDBConnectionProxyOptionalKeyPath,
        _ key: WebCore.IDBKeyData,
        _ value: WebCore.IDBValue,
        _ recordID: WebCore.IDBClient.IDBConnectionProxyOptionalRecordID
    ) {
        state.transactions.withLock { locked in
            guard let operation = locked.operation(requestIdentifier) else {
                return
            }
            Self.generateIndexKeyForRecordOnContextThread(operation, requestIdentifier, indexInfo, keyPath, key, value, recordID)
        }
    }

    /// Forgets an operation whose transaction finished.
    @cxx
    @implementation
    public func forgetActiveOperation(_ identifier: WebCore.IDBResourceIdentifier) {
        var removed: WebCore.IDBClient.TransactionOperation?
        state.transactions.withLock { removed = $0.takeOperation(identifier) }
        withExtendedLifetime(removed) {}
    }

    // MARK: Transactions

    /// Records a transaction until the server starts it.
    @cxx
    @implementation
    public func addPendingTransaction(_ transaction: WebCore.IDBTransaction, _ identifier: WebCore.IDBResourceIdentifier) {
        state.transactions.withLock { locked in
            assert(!locked.hasTransaction(identifier))
            locked.addTransaction(transaction, identifier, .pending)
        }
    }

    /// Records a transaction until the server commits it.
    @cxx
    @implementation
    public func addCommittingTransaction(_ transaction: WebCore.IDBTransaction, _ identifier: WebCore.IDBResourceIdentifier) {
        state.transactions.withLock { locked in
            assert(!locked.containsTransaction(identifier, .committing))
            locked.addTransaction(transaction, identifier, .committing)
        }
    }

    /// Records a transaction until the server aborts it.
    @cxx
    @implementation
    public func addAbortingTransaction(_ transaction: WebCore.IDBTransaction, _ identifier: WebCore.IDBResourceIdentifier) {
        state.transactions.withLock { locked in
            assert(!locked.containsTransaction(identifier, .aborting))
            locked.addTransaction(transaction, identifier, .aborting)
        }
    }

    private func takeTransaction(
        _ identifier: WebCore.IDBResourceIdentifier,
        _ stage: IDBConnectionProxyTransactionState.Stage
    ) -> WebCore.IDBClient.IDBConnectionProxyTransaction {
        // A RefPtr, which the didXOnOriginThread functions move into the hand-off.
        var taken = WebCore.IDBClient.IDBConnectionProxyTransaction()
        state.transactions.withLock { taken = .init($0.takeTransaction(identifier, stage)) }
        return taken
    }

    /// Delivers the server's start of a transaction.
    func didStartTransaction(_ transactionIdentifier: WebCore.IDBResourceIdentifier, _ error: WebCore.IDBError) {
        var transaction = takeTransaction(transactionIdentifier, .pending)
        Self.didStartOnOriginThread(&transaction, error)
    }

    /// Delivers the server's commit of a transaction.
    func didCommitTransaction(_ transactionIdentifier: WebCore.IDBResourceIdentifier, _ error: WebCore.IDBError) {
        var transaction = takeTransaction(transactionIdentifier, .committing)
        Self.didCommitOnOriginThread(&transaction, error)
    }

    /// Delivers the server's abort of a transaction.
    func didAbortTransaction(_ transactionIdentifier: WebCore.IDBResourceIdentifier, _ error: WebCore.IDBError) {
        var transaction = takeTransaction(transactionIdentifier, .aborting)
        Self.didAbortOnOriginThread(&transaction, error)
    }

    /// Forgets a finished transaction in every stage.
    @cxx
    @implementation
    public func forgetTransactionRecords(_ identifier: WebCore.IDBResourceIdentifier) {
        // The removed transactions are released here, after the lock.
        var removed: [WebCore.IDBTransaction] = []
        state.transactions.withLock { removed = $0.removeTransaction(identifier) }
        withExtendedLifetime(removed) {}
    }

    // MARK: Database connections

    /// Records a database connection, without keeping its database alive.
    @cxx
    @implementation
    public func addDatabaseConnection(
        _ identifier: WebCore.IDBDatabaseConnectionIdentifier,
        _ database: WebCore.IDBClient.IDBConnectionProxyWeakDatabase
    ) {
        state.requests.withLock { $0.addDatabaseConnection(identifier, database) }
    }

    /// Forgets a closed database connection.
    @cxx
    @implementation
    public func unregisterDatabaseConnection(_ identifier: WebCore.IDBDatabaseConnectionIdentifier) {
        state.requests.withLock { $0.removeDatabaseConnection(identifier) }
    }

    private func databaseConnection(
        _ identifier: WebCore.IDBDatabaseConnectionIdentifier
    ) -> WebCore.IDBClient.IDBConnectionProxyWeakDatabase? {
        var found: WebCore.IDBClient.IDBConnectionProxyWeakDatabase?
        state.requests.withLock { found = $0.databaseConnection(identifier) }
        return found
    }

    /// Forgets a connection whose database is gone, as the C++ lookup did.
    private func forgetDatabaseConnection(_ identifier: WebCore.IDBDatabaseConnectionIdentifier) {
        state.requests.withLock { $0.removeDatabaseConnection(identifier) }
    }

    /// Delivers a version change event, or closes the connection of a suspended page.
    func fireVersionChangeEvent(
        _ databaseConnectionIdentifier: WebCore.IDBDatabaseConnectionIdentifier,
        _ requestIdentifier: WebCore.IDBResourceIdentifier,
        _ requestedVersion: UInt64
    ) {
        guard let database = databaseConnection(databaseConnectionIdentifier) else {
            return
        }
        if !fireVersionChangeEventOnContextThread(database, databaseConnectionIdentifier, requestIdentifier, requestedVersion) {
            forgetDatabaseConnection(databaseConnectionIdentifier)
        }
    }

    /// Delivers the server's close of a connection.
    func didCloseFromServer(_ databaseConnectionIdentifier: WebCore.IDBDatabaseConnectionIdentifier, _ error: WebCore.IDBError) {
        guard let database = databaseConnection(databaseConnectionIdentifier) else {
            return
        }
        if !Self.didCloseFromServerOnContextThread(database, error) {
            forgetDatabaseConnection(databaseConnectionIdentifier)
        }
    }

    /// Closes every connection, fails every open request and every database-info callback, each in the order the
    /// C++ maps iterated them.
    func connectionToServerLost(_ error: WebCore.IDBError) {
        let state = self.state

        var databaseConnectionIdentifiers: [WebCore.IDBDatabaseConnectionIdentifier] = []
        state.requests.withLock { databaseConnectionIdentifiers = $0.databaseConnectionIdentifiersInOrder() }
        for identifier in databaseConnectionIdentifiers {
            guard let database = databaseConnection(identifier) else {
                continue
            }
            if !Self.connectionToServerLostOnContextThread(database, error) {
                forgetDatabaseConnection(identifier)
            }
        }

        // Only the identifiers are copied: a copy of the requests would keep every thread's request alive here,
        // and this thread's release could be the last once a worker has finished with it.
        var openRequestIdentifiers: [WebCore.IDBResourceIdentifier] = []
        state.requests.withLock { openRequestIdentifiers = $0.openRequestIdentifiersInOrder() }
        for identifier in openRequestIdentifiers {
            // A request completed since the copy was taken is not failed, as the C++ looked each up again.
            var onThisThread: WebCore.IDBOpenDBRequest?
            state.requests.withLock { locked in
                guard let request = locked.openRequest(identifier) else {
                    return
                }
                if Self.canAccessOriginThread(request) {
                    onThisThread = request
                    return
                }
                // Post while holding the lock so the map keeps a reference if the worker's context is already gone.
                Self.requestFailedOnOriginThread(request, error)
            }
            if let onThisThread {
                Self.requestFailedOnOriginThread(onThisThread, error)
            }
        }

        var infoCallbackIdentifiers: [WebCore.IDBResourceIdentifier] = []
        state.requests.withLock { infoCallbackIdentifiers = $0.databaseInfoCallbackIdentifiersInOrder() }
        for identifier in infoCallbackIdentifiers {
            var taken = WebCore.IDBClient.IDBConnectionProxyDatabaseInfoCallback()
            state.requests.withLock { taken = .init($0.takeDatabaseInfoCallback(identifier)) }
            Self.databaseNamesUnavailableOnOriginThread(&taken)
        }
    }

    // MARK: Database-info callbacks

    /// Records a request for the databases' names and versions until the server answers it.
    @cxx
    @implementation
    public func addDatabaseInfoCallback(_ request: WebCore.IDBDatabaseNameAndVersionRequest, _ identifier: WebCore.IDBResourceIdentifier) {
        state.requests.withLock { $0.addDatabaseInfoCallback(request, identifier) }
    }

    /// Takes the request for the databases' names and versions that the server answered.
    @cxx
    @implementation
    public func takeDatabaseInfoCallback(
        _ identifier: WebCore.IDBResourceIdentifier
    ) -> WebCore.IDBClient.IDBConnectionProxyDatabaseInfoCallback {
        var taken: WebCore.IDBDatabaseNameAndVersionRequest?
        state.requests.withLock { taken = $0.takeDatabaseInfoCallback(identifier) }
        return .init(taken)
    }

    // MARK: A context's teardown and suspension

    /// Fails the current thread's requests, transactions, operations and database-info callbacks.
    ///
    /// A worker's teardown calls it. Each is taken out under the lock and failed after it is released, so a callback that opens
    /// again does not wait on the proxy's lock.
    @cxx
    @implementation
    public func abortActivitiesForCurrentThread() {
        let state = self.state

        var openRequests: [(WebCore.IDBResourceIdentifier, WebCore.IDBOpenDBRequest)] = []
        // Only this thread's are copied out of the lock: another thread's object must not be released last here.
        state.requests.withLock { openRequests = $0.openRequestsInOrder(where: { Self.isOnCurrentThread($0) }) }
        for (identifier, request) in openRequests where Self.isOnCurrentThread(request) {
            var taken: WebCore.IDBOpenDBRequest?
            state.requests.withLock { taken = $0.takeOpenRequest(identifier) }
            if let taken {
                Self.requestRemoved(taken)
            }
        }

        abortTransactionsForCurrentThread(.pending, Self.pendingTransactionRemoved)
        abortTransactionsForCurrentThread(.committing, Self.committingTransactionRemoved)
        abortTransactionsForCurrentThread(.aborting, Self.abortingTransactionRemoved)

        var operations: [(WebCore.IDBResourceIdentifier, WebCore.IDBClient.TransactionOperation)] = []
        state.transactions.withLock { operations = $0.operations(where: { Self.isOnCurrentThread($0) }) }
        var removedOperations: [WebCore.IDBClient.TransactionOperation] = []
        for (identifier, operation) in operations where Self.isOnCurrentThread(operation) {
            var taken: WebCore.IDBClient.TransactionOperation?
            state.transactions.withLock { taken = $0.takeOperation(identifier) }
            if let taken {
                removedOperations.append(taken)
            }
        }
        for operation in removedOperations {
            Self.operationRemoved(operation)
        }

        var infoCallbacks: [(WebCore.IDBResourceIdentifier, WebCore.IDBDatabaseNameAndVersionRequest)] = []
        state.requests.withLock { infoCallbacks = $0.databaseInfoCallbacksInOrder(where: { Self.isOnCurrentThread($0) }) }
        for (identifier, request) in infoCallbacks where Self.isOnCurrentThread(request) {
            var taken: WebCore.IDBDatabaseNameAndVersionRequest?
            state.requests.withLock { taken = $0.takeDatabaseInfoCallback(identifier) }
            if let taken {
                Self.databaseInfoCallbackRemoved(taken)
            }
        }
    }

    private func abortTransactionsForCurrentThread(
        _ stage: IDBConnectionProxyTransactionState.Stage,
        _ removed: (WebCore.IDBTransaction) -> Void
    ) {
        let state = self.state
        var transactions: [(WebCore.IDBResourceIdentifier, WebCore.IDBTransaction)] = []
        state.transactions.withLock { transactions = $0.transactions(in: stage, where: { Self.isOnCurrentThread($0) }) }
        for (identifier, transaction) in transactions where Self.isOnCurrentThread(transaction) {
            var taken: WebCore.IDBTransaction?
            state.transactions.withLock { taken = $0.takeTransaction(identifier, stage) }
            if let taken {
                removed(taken)
            }
        }
    }

    /// Marks the context's databases and open requests suspended or not, as its page enters or leaves the cache.
    @cxx
    @implementation
    public func setContextSuspended(_ currentContext: WebCore.ScriptExecutionContext, _ isContextSuspended: Bool) {
        let state = self.state

        var databases: [WebCore.IDBClient.IDBConnectionProxyWeakDatabase] = []
        state.requests.withLock { databases = $0.databaseConnections() }
        for database in databases {
            Self.setContextSuspendedIfInContext(database, currentContext, isContextSuspended)
        }

        var openRequests: [(WebCore.IDBResourceIdentifier, WebCore.IDBOpenDBRequest)] = []
        state.requests.withLock { openRequests = $0.openRequestsInOrder(where: { Self.isOnCurrentThread($0) }) }
        for (_, request) in openRequests where Self.isOnCurrentThread(request) {
            Self.setContextSuspendedIfInContext(request, currentContext, isContextSuspended)
        }
    }
}
