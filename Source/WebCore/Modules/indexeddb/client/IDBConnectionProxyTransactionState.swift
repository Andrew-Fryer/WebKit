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
internal import WebCore_Private.Core.IDBResourceIdentifier
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.TransactionOperation

/// A connection proxy's transactions waiting on the server to start, commit or abort, and its operations waiting on
/// a result, under one lock.
///
/// Threads: transactions and operations are added on their context's thread (the main thread or a worker's), taken on
/// the main thread when the server answers, and removed on their context's thread when they finish or at a worker's
/// teardown.
final class IDBConnectionProxyTransactionState: @unchecked Sendable {
    /// The three maps of transactions, by what the transaction waits on.
    enum Stage {
        case pending
        case committing
        case aborting
    }

    private let lock = Mutex<Void>(())
    private var pendingTransactions: [WebCore.IDBResourceIdentifier: WebCore.IDBTransaction] = [:]
    private var committingTransactions: [WebCore.IDBResourceIdentifier: WebCore.IDBTransaction] = [:]
    private var abortingTransactions: [WebCore.IDBResourceIdentifier: WebCore.IDBTransaction] = [:]
    private var activeOperations: [WebCore.IDBResourceIdentifier: WebCore.IDBClient.TransactionOperation] = [:]

    /// The state, for the duration of one withLock call.
    ///
    /// Its members are map operations only.
    struct Locked: ~Copyable, ~Sendable {
        private let state: IDBConnectionProxyTransactionState

        fileprivate init(state: IDBConnectionProxyTransactionState) {
            self.state = state
        }

        private func transactions(
            _ stage: Stage
        ) -> ReferenceWritableKeyPath<IDBConnectionProxyTransactionState, [WebCore.IDBResourceIdentifier: WebCore.IDBTransaction]> {
            switch stage {
            case .pending:
                \.pendingTransactions
            case .committing:
                \.committingTransactions
            case .aborting:
                \.abortingTransactions
            }
        }

        func hasTransaction(_ identifier: WebCore.IDBResourceIdentifier) -> Bool {
            state.pendingTransactions[identifier] != nil || state.committingTransactions[identifier] != nil
                || state.abortingTransactions[identifier] != nil
        }

        func addTransaction(_ transaction: WebCore.IDBTransaction, _ identifier: WebCore.IDBResourceIdentifier, _ stage: Stage) {
            state[keyPath: transactions(stage)][identifier] = transaction
        }

        func containsTransaction(_ identifier: WebCore.IDBResourceIdentifier, _ stage: Stage) -> Bool {
            state[keyPath: transactions(stage)][identifier] != nil
        }

        func takeTransaction(_ identifier: WebCore.IDBResourceIdentifier, _ stage: Stage) -> WebCore.IDBTransaction? {
            state[keyPath: transactions(stage)].removeValue(forKey: identifier)
        }

        /// The stage's transactions `keep` accepts. `keep` runs under the lock, so a transaction it rejects is never
        /// retained beyond it: a transaction of another thread must not be released last by the caller.
        func transactions(
            in stage: Stage,
            where keep: (WebCore.IDBTransaction) -> Bool
        ) -> [(WebCore.IDBResourceIdentifier, WebCore.IDBTransaction)] {
            state[keyPath: transactions(stage)].compactMap { keep($0.value) ? ($0.key, $0.value) : nil }
        }

        /// Returns what it removed, so that the caller releases it after the lock.
        func removeTransaction(_ identifier: WebCore.IDBResourceIdentifier) -> [WebCore.IDBTransaction] {
            [
                state.pendingTransactions.removeValue(forKey: identifier),
                state.committingTransactions.removeValue(forKey: identifier),
                state.abortingTransactions.removeValue(forKey: identifier),
            ]
            .compactMap { $0 }
        }

        func addOperation(_ operation: WebCore.IDBClient.TransactionOperation, _ identifier: WebCore.IDBResourceIdentifier) {
            assert(state.activeOperations[identifier] == nil)
            state.activeOperations[identifier] = operation
        }

        func operation(_ identifier: WebCore.IDBResourceIdentifier) -> WebCore.IDBClient.TransactionOperation? {
            state.activeOperations[identifier]
        }

        func takeOperation(_ identifier: WebCore.IDBResourceIdentifier) -> WebCore.IDBClient.TransactionOperation? {
            state.activeOperations.removeValue(forKey: identifier)
        }

        /// The operations `keep` accepts, filtered under the lock as transactions(in:where:) is.
        func operations(
            where keep: (WebCore.IDBClient.TransactionOperation) -> Bool
        ) -> [(WebCore.IDBResourceIdentifier, WebCore.IDBClient.TransactionOperation)] {
            state.activeOperations.compactMap { keep($0.value) ? ($0.key, $0.value) : nil }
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

extension IDBConnectionProxyTransactionState: CustomReflectable {
    /// Empty, so that reflection does not read the state without the lock.
    var customMirror: Mirror { Mirror(self, children: [:]) }
}
