// Copyright (C) 2015, 2016 Apple Inc. All rights reserved.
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
internal import WebCore_Private.Core.DOMException
internal import WebCore_Private.Core.Event
internal import WebCore_Private.Core.ExceptionCode
internal import WebCore_Private.Core.ExceptionOr
internal import WebCore_Private.Core.IDBConnectionProxy
internal import WebCore_Private.Core.IDBDatabase
internal import WebCore_Private.Core.IDBDatabaseInfo
internal import WebCore_Private.Core.IDBError
internal import WebCore_Private.Core.IDBObjectStore
internal import WebCore_Private.Core.IDBObjectStoreIdentifier
internal import WebCore_Private.Core.IDBObjectStoreInfo
internal import WebCore_Private.Core.IDBOpenDBRequest
internal import WebCore_Private.Core.IDBResourceIdentifier
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.IDBTransactionInfo
internal import WebCore_Private.Core.IDBVersionChangeEvent
internal import WebCore_Private.Core.Logging
internal import wtf

private func logIndexedDB(_ message: Swift.String, _ transactionIdentifier: WebCore.IDBResourceIdentifier) {
    logIndexedDB { stream in
        stream.appendUTF8(message.utf8.span)
        stream.append(transactionIdentifier.loggingString())
    }
}

// The identifiers and names behind the accessors that return a reference into their owner.
extension WebCore.IDBTransactionInfo {
    /// The transaction's identifier.
    fileprivate var identifierCopy: WebCore.IDBResourceIdentifier {
        // The info is borrowed for the read, and the identifier is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe identifier().pointee
        #else
        unsafe __identifierUnsafe().pointee
        #endif
    }
}

extension WebCore.IDBTransaction {
    /// The transaction's identifier.
    fileprivate var infoIdentifier: WebCore.IDBResourceIdentifier {
        // The transaction is borrowed for the read, and the identifier is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe info().pointee.identifierCopy
        #else
        unsafe __infoUnsafe().pointee.identifierCopy
        #endif
    }

    /// The version a version change transaction changes the database to.
    fileprivate var infoNewVersion: UInt64 {
        // The transaction is borrowed for the read, and the version is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe info().pointee.newVersion()
        #else
        unsafe __infoUnsafe().pointee.newVersion()
        #endif
    }
}

extension WebCore.IDBObjectStore {
    /// The object store's identifier.
    fileprivate var infoIdentifier: WebCore.IDBObjectStoreIdentifier {
        // The object store is borrowed for the read, and the identifier is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe info().pointee.identifier()
        #else
        unsafe __infoUnsafe().pointee.identifier()
        #endif
    }

    /// The object store's name.
    fileprivate var infoName: WTF.String {
        // The object store is borrowed for the read, and the name is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe info().pointee.nameValue()
        #else
        unsafe __infoUnsafe().pointee.nameValue()
        #endif
    }
}

extension WebCore.IDBDatabase {
    /// The database's version.
    @cxx
    @implementation
    public func version() -> UInt64 {
        m_info.version()
    }

    /// The database's name.
    @cxx
    @implementation
    public func name() -> WTF.String {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        m_info.nameValue()
    }

    /// Renames `objectStore` to `newName` in the database's info and in the running version change transaction.
    @cxx
    @implementation
    public func renameObjectStore(_ objectStore: WebCore.IDBObjectStore, _ newName: WTF.String) {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        guard let versionChangeTransaction = m_versionChangeTransaction.get() else {
            WTFCrash()
        }
        assert(m_info.hasObjectStore(objectStore.infoName))

        m_info.renameObjectStore(objectStore.infoIdentifier, newName)

        versionChangeTransaction.renameObjectStore(objectStore, newName)
    }

    /// Deletes the object store named `objectStoreName` in the running version change transaction.
    @cxx
    @implementation
    public func deleteObjectStore(_ objectStoreName: WTF.String) -> WebCore.IDBVoidResult {
        logIndexedDB("IDBDatabase::deleteObjectStore")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        guard let versionChangeTransaction = m_versionChangeTransaction.get() else {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String(
                        """
                        Failed to execute 'deleteObjectStore' on 'IDBDatabase': The database is not running a version change \
                        transaction.
                        """
                    )
                )
            )
        }

        if !versionChangeTransaction.isActive() {
            return .init(consuming: WebCore.Exception(.TransactionInactiveError))
        }

        if !m_info.hasObjectStore(objectStoreName) {
            return .init(
                consuming: WebCore.Exception(
                    .NotFoundError,
                    WTF.String("Failed to execute 'deleteObjectStore' on 'IDBDatabase': The specified object store was not found.")
                )
            )
        }

        m_info.deleteObjectStore(objectStoreName)
        versionChangeTransaction.deleteObjectStore(objectStoreName)

        return .init()
    }

    /// Closes the connection once its transactions have finished.
    @cxx
    @implementation
    public func close() {
        logIndexedDB("IDBDatabase::close - \(m_databaseConnectionIdentifier.toUInt64())")

        if !m_closePending {
            m_closePending = true
            m_connectionProxy.get().databaseConnectionPendingClose(self)
        }

        maybeCloseInServer()
    }

    /// Handles the server closing the connection with `error`.
    @cxx
    @implementation
    public func didCloseFromServer(_ error: WebCore.IDBError) {
        logIndexedDB("IDBDatabase::didCloseFromServer - \(m_databaseConnectionIdentifier.toUInt64())")

        connectionToServerLost(error)
    }

    /// Tells the server the connection is closed, once a close is pending and no transaction is active or committing.
    @cxx
    @implementation
    public func maybeCloseInServer() {
        logIndexedDB("IDBDatabase::maybeCloseInServer - \(m_databaseConnectionIdentifier.toUInt64())")

        if m_closedInServer {
            return
        }

        // 3.3.9 Database closing steps
        // Wait for all transactions created using this connection to complete.
        // Once they are complete, this connection is closed.
        if !m_activeTransactions.isEmpty() || !m_committingTransactions.isEmpty() {
            return
        }

        m_closedInServer = true
        m_connectionProxy.get().databaseConnectionClosed(self)
    }

    @inline(never)
    private static func withProtectedSelf(_ protectedSelf: consuming WebCore.IDBDatabase, _ body: () -> Void) {
        withExtendedLifetime(protectedSelf) {
            body()
        }
    }

    /// Dispatches `event`, and tells the server when a versionchange event has fired.
    @cxx
    @implementation
    public func dispatchEvent(_ event: WebCore.Event) {
        Self.withProtectedSelf(self) {
            logIndexedDB("IDBDatabase::dispatchEvent (\(m_databaseConnectionIdentifier.toUInt64()))")
            // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

            guard let versionChangeEvent = dispatchEventToListeners(event).get() else {
                return
            }
            // A script-made event has no request identifier: stop as the C++'s hardened optional dereference does (a trap).
            guard let requestIdentifier = versionChangeEvent.requestIdentifier().value else {
                preconditionFailure()
            }
            m_connectionProxy.get().didFireVersionChangeEvent(m_databaseConnectionIdentifier, requestIdentifier)
        }
    }

    /// Creates the version change transaction that `request` runs, and makes it the database's active one.
    @cxx
    @implementation
    public func startVersionChangeTransaction(
        _ info: WebCore.IDBTransactionInfo,
        _ request: WebCore.IDBOpenDBRequest
    ) -> WebCore.IDBTransactionRef {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(m_versionChangeTransaction.get() == nil)
        assert(info.mode() == .Versionchange)
        assert(!m_closePending)
        assert(scriptExecutionContext() != nil)

        logIndexedDB("IDBDatabase::startVersionChangeTransaction ", info.identifierCopy)

        let transaction = WebCore.IDBTransaction.create(self, info, request)
        m_versionChangeTransaction = .init(transaction.ptr())

        addActiveTransaction(transaction.get())

        return transaction
    }

    /// Records `transaction` as active once the server has started it, unless the client already committed or aborted it.
    @cxx
    @implementation
    public func didStartTransaction(_ transaction: WebCore.IDBTransaction) {
        let identifier = transaction.infoIdentifier
        logIndexedDB("IDBDatabase::didStartTransaction ", identifier)
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(m_versionChangeTransaction.get() == nil)

        // It is possible for the client to have aborted or committed a transaction
        // before the server replies back that it has started.
        if m_abortingTransactions.contains(identifier) || m_committingTransactions.contains(identifier) {
            return
        }

        addActiveTransaction(transaction)
    }

    /// Moves `transaction` from the active transactions to the committing ones.
    @cxx
    @implementation
    public func willCommitTransaction(_ transaction: WebCore.IDBTransaction) {
        let identifier = transaction.infoIdentifier
        logIndexedDB("IDBDatabase::willCommitTransaction ", identifier)
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        guard let activeTransaction = m_activeTransactions.take(identifier).get() else {
            WTFCrash()
        }
        addCommittingTransaction(activeTransaction)
    }

    /// Takes the new version from the version change transaction once it has committed, and forgets `transaction`.
    @cxx
    @implementation
    public func didCommitTransaction(_ transaction: WebCore.IDBTransaction) {
        let identifier = transaction.infoIdentifier
        logIndexedDB("IDBDatabase::didCommitTransaction ", identifier)
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_versionChangeTransaction.get()?.infoIdentifier == identifier {
            m_info.setVersion(transaction.infoNewVersion)
        }

        didCommitOrAbortTransaction(transaction)
    }

    /// Forgets `transaction` once it has committed or aborted, and closes the connection in the server if a close is pending.
    @cxx
    @implementation
    public func didCommitOrAbortTransaction(_ transaction: WebCore.IDBTransaction) {
        let identifier = transaction.infoIdentifier
        logIndexedDB("IDBDatabase::didCommitOrAbortTransaction ", identifier)
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_versionChangeTransaction.get()?.infoIdentifier == identifier {
            m_versionChangeTransaction = .init()
        }

        assert(
            [
                m_activeTransactions.contains(identifier),
                m_committingTransactions.contains(identifier),
                m_abortingTransactions.contains(identifier),
            ]
            .count(where: { $0 }) == 1
        )

        m_activeTransactions.remove(identifier)
        m_committingTransactions.remove(identifier)
        m_abortingTransactions.remove(identifier)

        if m_closePending {
            maybeCloseInServer()
        }
    }
}
