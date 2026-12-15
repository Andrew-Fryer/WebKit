// Copyright (C) 2015-2026 Apple Inc. All rights reserved.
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
internal import WebCore_Private.Core.ExceptionCode
internal import WebCore_Private.Core.ExceptionOr
internal import WebCore_Private.Core.IDBCursorInfo
internal import WebCore_Private.Core.IDBGetRecordData
internal import WebCore_Private.Core.IDBIndex
internal import WebCore_Private.Core.IDBKeyRange
internal import WebCore_Private.Core.IDBKeyRangeData
internal import WebCore_Private.Core.IDBObjectStore
internal import WebCore_Private.Core.IDBRequest
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.Logging
internal import wtf

extension WebCore.IDBObjectStore {
    /// Whether the store generates its keys.
    @cxx
    @implementation
    public func autoIncrement() -> Bool {
        m_info.autoIncrement()
    }

    /// Marks the store as deleted; its requests then fail with an `InvalidStateError`.
    @cxx
    @implementation
    public func markAsDeleted() {
        m_deleted = true
    }

    /// Reads the record at the only key of `keyRange`, or the first one in its range.
    @cxx
    @implementation
    public func get(_ keyRange: WebCore.IDBKeyRange?) -> WebCore.IDBRequestResult {
        logIndexedDB("IDBObjectStore::get")
        let transaction = m_transaction.get()
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_deleted {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'get' on 'IDBObjectStore': The object store has been deleted.")
                )
            )
        }

        if !transaction.isActive() {
            return .init(consuming: WebCore.Exception(.TransactionInactiveError, WTF.String()))
        }

        let keyRangeData = WebCore.IDBKeyRangeData(keyRange)
        if !keyRangeData.isValid() {
            return .init(consuming: WebCore.Exception(.DataError, WTF.String()))
        }

        return .init(
            consuming: transaction.requestGetRecord(self, WebCore.IDBGetRecordData(keyRangeData: keyRangeData, type: .KeyAndValue))
        )
    }

    /// Reads the key of the record at the only key of `keyRange`, or of the first one in its range.
    @cxx
    @implementation
    public func getKey(_ keyRange: WebCore.IDBKeyRange?) -> WebCore.IDBRequestResult {
        logIndexedDB("IDBObjectStore::getKey")
        let transaction = m_transaction.get()
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_deleted {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'getKey' on 'IDBObjectStore': The object store has been deleted.")
                )
            )
        }

        if !transaction.isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute 'getKey' on 'IDBObjectStore': The transaction is inactive or finished.")
                )
            )
        }

        let keyRangeData = WebCore.IDBKeyRangeData(keyRange)
        if !keyRangeData.isValid() {
            return .init(
                consuming: WebCore.Exception(
                    .DataError,
                    WTF.String("Failed to execute 'getKey' on 'IDBObjectStore': The parameter is not a valid key range.")
                )
            )
        }

        return .init(
            consuming: transaction.requestGetRecord(self, WebCore.IDBGetRecordData(keyRangeData: keyRangeData, type: .KeyOnly))
        )
    }

    /// Clears the store.
    @cxx
    @implementation
    public func clear() -> WebCore.IDBRequestResult {
        logIndexedDB("IDBObjectStore::clear")
        let transaction = m_transaction.get()
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        // The IDB spec for several IDBObjectStore methods states that transaction related exceptions should fire before
        // the exception for an object store being deleted.
        // However, a handful of W3C IDB tests expect the deleted exception even though the transaction inactive exception also applies.
        // Additionally, Chrome and Edge agree with the test, as does Legacy IDB in WebKit.
        // Until this is sorted out, we'll agree with the test and the majority share browsers.
        if m_deleted {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'clear' on 'IDBObjectStore': The object store has been deleted.")
                )
            )
        }

        if !transaction.isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute 'clear' on 'IDBObjectStore': The transaction is inactive or finished.")
                )
            )
        }

        if transaction.isReadOnly() {
            return .init(
                consuming: WebCore.Exception(
                    .ReadonlyError,
                    WTF.String("Failed to execute 'clear' on 'IDBObjectStore': The transaction is read-only.")
                )
            )
        }

        return .init(consuming: transaction.requestClearObjectStore(self))
    }

    /// Counts the records in `keyRange`, all of them when it is null.
    @cxx
    @implementation
    public func count(_ keyRange: WebCore.IDBKeyRange?) -> WebCore.IDBRequestResult {
        logIndexedDB("IDBObjectStore::count")

        return doCount(keyRange != nil ? WebCore.IDBKeyRangeData(keyRange) : WebCore.IDBKeyRangeData.allKeys())
    }

    /// Counts the records in `range`, once the store and the transaction allow it.
    @cxx
    @implementation
    public func doCount(_ range: WebCore.IDBKeyRangeData) -> WebCore.IDBRequestResult {
        let transaction = m_transaction.get()
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        // The IDB spec for several IDBObjectStore methods states that transaction related exceptions should fire before
        // the exception for an object store being deleted.
        // However, a handful of W3C IDB tests expect the deleted exception even though the transaction inactive exception also applies.
        // Additionally, Chrome and Edge agree with the test, as does Legacy IDB in WebKit.
        // Until this is sorted out, we'll agree with the test and the majority share browsers.
        if m_deleted {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'count' on 'IDBObjectStore': The object store has been deleted.")
                )
            )
        }

        if !transaction.isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute 'count' on 'IDBObjectStore': The transaction is inactive or finished.")
                )
            )
        }

        if !range.isValid() {
            return .init(
                consuming: WebCore.Exception(
                    .DataError,
                    WTF.String("Failed to execute 'count' on 'IDBObjectStore': The parameter is not a valid key.")
                )
            )
        }

        return .init(consuming: transaction.requestCount(self, range))
    }
}

extension WebCore.IDBObjectStore {
    /// Checks that the store and the transaction allow a delete.
    ///
    /// The C++ `doDelete` then calls the script's function,
    /// which can run script, and `finishDelete` takes the range it made.
    @cxx
    @implementation
    public func checkDelete() -> WebCore.IDBCheckResult {
        logIndexedDB("IDBObjectStore::deleteFunction")
        let transaction = m_transaction.get()
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        // The IDB spec for several IDBObjectStore methods states that transaction related exceptions should fire before
        // the exception for an object store being deleted.
        // However, a handful of W3C IDB tests expect the deleted exception even though the transaction inactive exception also applies.
        // Additionally, Chrome and Edge agree with the test, as does Legacy IDB in WebKit.
        // Until this is sorted out, we'll agree with the test and the majority share browsers.
        if m_deleted {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'delete' on 'IDBObjectStore': The object store has been deleted.")
                )
            )
        }

        if !transaction.isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute 'delete' on 'IDBObjectStore': The transaction is inactive or finished.")
                )
            )
        }

        if transaction.isReadOnly() {
            return .init(
                consuming: WebCore.Exception(
                    .ReadonlyError,
                    WTF.String("Failed to execute 'delete' on 'IDBObjectStore': The transaction is read-only.")
                )
            )
        }

        return .init()
    }

    /// Deletes the records in `keyRange`, which the script's function made, once the range is valid.
    @cxx
    @implementation
    public func finishDelete(_ keyRange: WebCore.IDBKeyRange?) -> WebCore.IDBRequestResult {
        let transaction = m_transaction.get()
        let keyRangeData = WebCore.IDBKeyRangeData(keyRange)
        if !keyRangeData.isValid() {
            return .init(
                consuming: WebCore.Exception(
                    .DataError,
                    WTF.String("Failed to execute 'delete' on 'IDBObjectStore': The parameter is not a valid key range.")
                )
            )
        }

        return .init(consuming: transaction.requestDeleteRecord(self, keyRangeData))
    }

    /// Checks that the store and the transaction allow opening a cursor of `cursorType`.
    ///
    /// The C++ `doOpenCursor` then
    /// calls the script's function, and `finishOpenCursor` takes the range it made.
    @cxx
    @implementation
    public func checkOpenCursor(_ cursorType: WebCore.IndexedDB.CursorType) -> WebCore.IDBCheckResult {
        let methodName = cursorType == .KeyOnly ? "openKeyCursor" : "openCursor"
        logIndexedDB("IDBObjectStore::\(methodName)")
        let transaction = m_transaction.get()
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_deleted {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute '\(methodName)' on 'IDBObjectStore': The object store has been deleted.")
                )
            )
        }

        if !transaction.isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute '\(methodName)' on 'IDBObjectStore': The transaction is inactive or finished.")
                )
            )
        }

        return .init()
    }

    /// Opens a cursor of `cursorType` over `keyRange`, which the script's function made.
    @cxx
    @implementation
    public func finishOpenCursor(
        _ direction: WebCore.IndexedDB.CursorDirection,
        _ cursorType: WebCore.IndexedDB.CursorType,
        _ keyRange: WebCore.IDBKeyRange?
    ) -> WebCore.IDBRequestResult {
        let transaction = m_transaction.get()
        let info = WebCore.IDBCursorInfo.objectStoreCursor(
            transaction,
            m_info.identifier(),
            WebCore.IDBKeyRangeData(keyRange),
            direction,
            cursorType
        )
        return .init(consuming: transaction.requestOpenCursor(self, info))
    }
}
