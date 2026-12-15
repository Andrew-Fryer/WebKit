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

internal import WebCore_Private.Core.IDBConnectionProxy
internal import WebCore_Private.Core.IDBConnectionToServer
internal import WebCore_Private.Core.IDBError
internal import WebCore_Private.Core.IDBResourceIdentifier
internal import WebCore_Private.Core.IDBResultData
internal import WebCore_Private.Core.Logging
internal import wtf

extension WebCore.IDBClient.IDBConnectionToServer {
    private func completeOperation(logging name: Swift.String, _ resultData: WebCore.IDBResultData) {
        logIndexedDB(name)
        m_proxy.get().completeOperation(resultData)
    }

    /// Delivers the result of deleting a database.
    @cxx
    @implementation
    public func didDeleteDatabase(_ resultData: WebCore.IDBResultData) {
        logIndexedDB("IDBConnectionToServer::didDeleteDatabase")
        m_proxy.get().didDeleteDatabase(resultData)
    }

    /// Delivers the result of opening a database.
    @cxx
    @implementation
    public func didOpenDatabase(_ resultData: WebCore.IDBResultData) {
        logIndexedDB("IDBConnectionToServer::didOpenDatabase")
        m_proxy.get().didOpenDatabase(resultData)
    }

    /// Delivers the result of creating an object store.
    @cxx
    @implementation
    public func didCreateObjectStore(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didCreateObjectStore", resultData)
    }

    /// Delivers the result of deleting an object store.
    @cxx
    @implementation
    public func didDeleteObjectStore(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didDeleteObjectStore", resultData)
    }

    /// Delivers the result of renaming an object store.
    @cxx
    @implementation
    public func didRenameObjectStore(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didRenameObjectStore", resultData)
    }

    /// Delivers the result of clearing an object store.
    @cxx
    @implementation
    public func didClearObjectStore(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didClearObjectStore", resultData)
    }

    /// Delivers the result of creating an index.
    @cxx
    @implementation
    public func didCreateIndex(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didCreateIndex", resultData)
    }

    /// Delivers the result of deleting an index.
    @cxx
    @implementation
    public func didDeleteIndex(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didDeleteIndex", resultData)
    }

    /// Delivers the result of renaming an index.
    @cxx
    @implementation
    public func didRenameIndex(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didRenameIndex", resultData)
    }

    /// Delivers the result of putting or adding a record.
    @cxx
    @implementation
    public func didPutOrAdd(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didPutOrAdd", resultData)
    }

    /// Delivers the result of getting a record.
    @cxx
    @implementation
    public func didGetRecord(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didGetRecord", resultData)
    }

    /// Delivers the result of getting all records.
    @cxx
    @implementation
    public func didGetAllRecords(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didGetAllRecords", resultData)
    }

    /// Delivers the result of counting records.
    @cxx
    @implementation
    public func didGetCount(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didGetCount", resultData)
    }

    /// Delivers the result of deleting records.
    @cxx
    @implementation
    public func didDeleteRecord(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didDeleteRecord", resultData)
    }

    /// Delivers the result of opening a cursor.
    @cxx
    @implementation
    public func didOpenCursor(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didOpenCursor", resultData)
    }

    /// Delivers the result of iterating a cursor.
    @cxx
    @implementation
    public func didIterateCursor(_ resultData: WebCore.IDBResultData) {
        completeOperation(logging: "IDBConnectionToServer::didIterateCursor", resultData)
    }

    /// Delivers the outcome of committing a transaction.
    @cxx
    @implementation
    public func didCommitTransaction(_ transactionIdentifier: WebCore.IDBResourceIdentifier, _ error: WebCore.IDBError) {
        logIndexedDB("IDBConnectionToServer::didCommitTransaction")
        assert(WTF.isMainThread())

        m_proxy.get().didCommitTransaction(transactionIdentifier, error)
    }

    /// Delivers the outcome of aborting a transaction.
    @cxx
    @implementation
    public func didAbortTransaction(_ transactionIdentifier: WebCore.IDBResourceIdentifier, _ error: WebCore.IDBError) {
        logIndexedDB("IDBConnectionToServer::didAbortTransaction")
        assert(WTF.isMainThread())

        m_proxy.get().didAbortTransaction(transactionIdentifier, error)
    }

    /// Asks a database connection to fire a versionchange event.
    @cxx
    @implementation
    public func fireVersionChangeEvent(
        _ databaseConnectionIdentifier: WebCore.IDBDatabaseConnectionIdentifier,
        _ requestIdentifier: WebCore.IDBResourceIdentifier,
        _ requestedVersion: UInt64
    ) {
        logIndexedDB("IDBConnectionToServer::fireVersionChangeEvent")
        assert(WTF.isMainThread())

        m_proxy.get().fireVersionChangeEvent(databaseConnectionIdentifier, requestIdentifier, requestedVersion)
    }

    /// Delivers the outcome of starting a transaction.
    @cxx
    @implementation
    public func didStartTransaction(_ transactionIdentifier: WebCore.IDBResourceIdentifier, _ error: WebCore.IDBError) {
        logIndexedDB("IDBConnectionToServer::didStartTransaction")
        assert(WTF.isMainThread())

        m_proxy.get().didStartTransaction(transactionIdentifier, error)
    }

    /// Tells a database connection that the server closed it.
    @cxx
    @implementation
    public func didCloseFromServer(_ databaseConnectionIdentifier: WebCore.IDBDatabaseConnectionIdentifier, _ error: WebCore.IDBError) {
        logIndexedDB("IDBConnectionToServer::didCloseFromServer")
        assert(WTF.isMainThread())

        m_proxy.get().didCloseFromServer(databaseConnectionIdentifier, error)
    }

    /// Marks the connection to the server as lost and fails everything waiting on it.
    @cxx
    @implementation
    public func connectionToServerLost(_ error: WebCore.IDBError) {
        logIndexedDB("IDBConnectionToServer::connectionToServerLost")
        assert(WTF.isMainThread())
        assert(m_serverConnectionIsValid)

        m_serverConnectionIsValid = false
        m_proxy.get().connectionToServerLost(error)
    }

    /// Tells an open request that other connections block its version change.
    @cxx
    @implementation
    public func notifyOpenDBRequestBlocked(_ requestIdentifier: WebCore.IDBResourceIdentifier, _ oldVersion: UInt64, _ newVersion: UInt64) {
        logIndexedDB("IDBConnectionToServer::didStartTransaction")
        assert(WTF.isMainThread())

        m_proxy.get().notifyOpenDBRequestBlocked(requestIdentifier, oldVersion, newVersion)
    }
}
