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

internal import Synchronization
internal import WebCore_Private.Core.IDBConnectionProxy
internal import WebCore_Private.Core.IDBDatabaseConnectionIdentifier
internal import WebCore_Private.Core.IDBDatabaseNameAndVersionRequest
internal import WebCore_Private.Core.IDBOpenDBRequest
internal import WebCore_Private.Core.IDBResourceIdentifier
internal import WebCore_Private.Core.SwiftIDBTypes

/// A connection proxy's open and delete requests, database connections and database-info callbacks, under one lock.
///
/// Each map has an order map beside it that a WTF HashMap with the same adds and removes would iterate in, because the
/// order the proxy delivers in when the connection to the server is lost reaches the page.
///
/// Threads: requests and callbacks are added on their context's thread (the main thread or a worker's) and taken on
/// the main thread when the server answers, or on the context's thread at a worker's teardown; database connections
/// are added and removed on their database's context thread and read on the main thread.
final class IDBConnectionProxyRequestState: @unchecked Sendable {
    private let lock = Mutex<Void>(())
    private var openRequests: [WebCore.IDBResourceIdentifier: WebCore.IDBOpenDBRequest] = [:]
    private var openRequestOrder = WebCore.IDBResourceIdentifierHashOrder()
    private var databaseConnections: [UInt64: WebCore.IDBClient.IDBConnectionProxyWeakDatabase] = [:]
    private var databaseConnectionOrder = WebCore.IDBClient.IDBDatabaseConnectionIdentifierHashOrder()
    private var databaseInfoCallbacks: [WebCore.IDBResourceIdentifier: WebCore.IDBDatabaseNameAndVersionRequest] = [:]
    private var databaseInfoCallbackOrder = WebCore.IDBResourceIdentifierHashOrder()

    /// The state, for the duration of one withLock call.
    ///
    /// Its members are map operations only.
    struct Locked: ~Copyable, ~Sendable {
        private let state: IDBConnectionProxyRequestState

        fileprivate init(state: IDBConnectionProxyRequestState) {
            self.state = state
        }

        func addOpenRequest(_ request: WebCore.IDBOpenDBRequest, _ identifier: WebCore.IDBResourceIdentifier) {
            assert(state.openRequests[identifier] == nil)
            state.openRequests[identifier] = request
            WebCore.idbResourceIdentifierHashOrderAdd(&state.openRequestOrder, identifier)
        }

        func openRequest(_ identifier: WebCore.IDBResourceIdentifier) -> WebCore.IDBOpenDBRequest? {
            state.openRequests[identifier]
        }

        func takeOpenRequest(_ identifier: WebCore.IDBResourceIdentifier) -> WebCore.IDBOpenDBRequest? {
            guard let request = state.openRequests.removeValue(forKey: identifier) else {
                return nil
            }
            WebCore.idbResourceIdentifierHashOrderRemove(&state.openRequestOrder, identifier)
            return request
        }

        /// The open requests identifiers in the order the C++ map iterated them.
        func openRequestIdentifiersInOrder() -> [WebCore.IDBResourceIdentifier] {
            let identifiers = WebCore.idbResourceIdentifierHashOrderKeys(&state.openRequestOrder)
            let count = WebCore.idbResourceIdentifierVectorSize(identifiers)
            return (0..<count).map { WebCore.idbResourceIdentifierVectorAt(identifiers, $0) }
        }

        /// The open requests `keep` accepts, in the order the C++ map iterated them. `keep` runs under the lock, so
        /// the requests it rejects are never retained beyond it: a request of another thread must not be
        /// released last by the caller.
        func openRequestsInOrder(
            where keep: (WebCore.IDBOpenDBRequest) -> Bool
        ) -> [(WebCore.IDBResourceIdentifier, WebCore.IDBOpenDBRequest)] {
            openRequestIdentifiersInOrder()
                .compactMap { identifier in
                    guard let request = state.openRequests[identifier], keep(request) else {
                        return nil
                    }
                    return (identifier, request)
                }
        }

        func addDatabaseConnection(
            _ identifier: WebCore.IDBDatabaseConnectionIdentifier,
            _ database: WebCore.IDBClient.IDBConnectionProxyWeakDatabase
        ) {
            assert(state.databaseConnections[identifier.toUInt64()] == nil)
            state.databaseConnections[identifier.toUInt64()] = database
            WebCore.IDBClient.idbDatabaseConnectionIdentifierHashOrderAdd(&state.databaseConnectionOrder, identifier)
        }

        func databaseConnection(_ identifier: WebCore.IDBDatabaseConnectionIdentifier) -> WebCore.IDBClient.IDBConnectionProxyWeakDatabase?
        {
            state.databaseConnections[identifier.toUInt64()]
        }

        func removeDatabaseConnection(_ identifier: WebCore.IDBDatabaseConnectionIdentifier) {
            if state.databaseConnections.removeValue(forKey: identifier.toUInt64()) != nil {
                WebCore.IDBClient.idbDatabaseConnectionIdentifierHashOrderRemove(&state.databaseConnectionOrder, identifier)
            }
        }

        /// The database connections' identifiers in the order the C++ map iterated them.
        func databaseConnectionIdentifiersInOrder() -> [WebCore.IDBDatabaseConnectionIdentifier] {
            let identifiers = WebCore.IDBClient.idbDatabaseConnectionIdentifierHashOrderKeys(&state.databaseConnectionOrder)
            let count = WebCore.IDBClient.idbDatabaseConnectionIdentifierVectorSize(identifiers)
            return (0..<count).map { WebCore.IDBClient.idbDatabaseConnectionIdentifierVectorAt(identifiers, $0) }
        }

        func databaseConnections() -> [WebCore.IDBClient.IDBConnectionProxyWeakDatabase] {
            Array(state.databaseConnections.values)
        }

        func addDatabaseInfoCallback(_ request: WebCore.IDBDatabaseNameAndVersionRequest, _ identifier: WebCore.IDBResourceIdentifier) {
            assert(state.databaseInfoCallbacks[identifier] == nil)
            state.databaseInfoCallbacks[identifier] = request
            WebCore.idbResourceIdentifierHashOrderAdd(&state.databaseInfoCallbackOrder, identifier)
        }

        func takeDatabaseInfoCallback(_ identifier: WebCore.IDBResourceIdentifier) -> WebCore.IDBDatabaseNameAndVersionRequest? {
            guard let request = state.databaseInfoCallbacks.removeValue(forKey: identifier) else {
                return nil
            }
            WebCore.idbResourceIdentifierHashOrderRemove(&state.databaseInfoCallbackOrder, identifier)
            return request
        }

        /// The database-info callbacks' identifiers in the order the C++ map iterated them.
        func databaseInfoCallbackIdentifiersInOrder() -> [WebCore.IDBResourceIdentifier] {
            let identifiers = WebCore.idbResourceIdentifierHashOrderKeys(&state.databaseInfoCallbackOrder)
            let count = WebCore.idbResourceIdentifierVectorSize(identifiers)
            return (0..<count).map { WebCore.idbResourceIdentifierVectorAt(identifiers, $0) }
        }

        /// The callbacks `keep` accepts, filtered under the lock as openRequestsInOrder(where:) is.
        func databaseInfoCallbacksInOrder(
            where keep: (WebCore.IDBDatabaseNameAndVersionRequest) -> Bool
        ) -> [(WebCore.IDBResourceIdentifier, WebCore.IDBDatabaseNameAndVersionRequest)] {
            databaseInfoCallbackIdentifiersInOrder()
                .compactMap { identifier in
                    guard let request = state.databaseInfoCallbacks[identifier], keep(request) else {
                        return nil
                    }
                    return (identifier, request)
                }
        }
    }

    /// Runs `body` with the lock held.
    ///
    /// A taken object leaves by assignment to a local the closure captures, and is
    /// delivered after the lock is released.
    func withLock<Result: Sendable>(_ body: (borrowing Locked) -> Result) -> Result {
        lock.withLock { _ in body(Locked(state: self)) }
    }
}

extension IDBConnectionProxyRequestState: CustomReflectable {
    /// Empty, so that reflection does not read the state without the lock.
    var customMirror: Mirror { Mirror(self, children: [:]) }
}
