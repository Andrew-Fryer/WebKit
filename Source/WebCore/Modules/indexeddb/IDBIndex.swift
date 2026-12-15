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
internal import WebCore_Private.Core.IDBKeyData
internal import WebCore_Private.Core.IDBKeyRange
internal import WebCore_Private.Core.IDBKeyRangeData
internal import WebCore_Private.Core.IDBObjectStore
internal import WebCore_Private.Core.IDBRequest
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.Logging
internal import wtf

extension WebCore.IDBIndex {
    /// Whether the index refuses a second record with the same key.
    @cxx
    @implementation
    public func unique() -> Bool {
        m_info.unique()
    }

    /// Whether an array key path indexes each of its elements.
    @cxx
    @implementation
    public func multiEntry() -> Bool {
        m_info.multiEntry()
    }

    /// Marks the index as deleted; its requests then fail with an `InvalidStateError`.
    @cxx
    @implementation
    public func markAsDeleted() {
        assert(!m_deleted)
        m_deleted = true
    }

    /// Counts the records in `keyRange`, all of them when it is null.
    @cxx
    @implementation
    public func count(_ keyRange: WebCore.IDBKeyRange?) -> WebCore.IDBRequestResult {
        logIndexedDB("IDBIndex::count")

        return doCount(keyRange != nil ? WebCore.IDBKeyRangeData(keyRange) : WebCore.IDBKeyRangeData.allKeys())
    }

    /// Counts the records in `range`, once the index, its object store and the transaction allow it.
    @cxx
    @implementation
    public func doCount(_ range: WebCore.IDBKeyRangeData) -> WebCore.IDBRequestResult {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        let objectStore = m_objectStore.get()

        if m_deleted || objectStore.isDeleted() {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'count' on 'IDBIndex': The index or its object store has been deleted.")
                )
            )
        }

        let transaction = objectStore.transaction()
        if !transaction.isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute 'count' on 'IDBIndex': The transaction is inactive or finished.")
                )
            )
        }

        if !range.isValid() {
            return .init(
                consuming: WebCore.Exception(
                    .DataError,
                    WTF.String("Failed to execute 'count' on 'IDBIndex': The parameter is not a valid key.")
                )
            )
        }

        return .init(consuming: transaction.requestCount(self, range))
    }
}

extension WebCore.IDBIndex {
    /// Checks that the index, its object store and the transaction allow opening a cursor of `cursorType`.
    ///
    /// The C++ `doOpenCursor` then calls the script's function, which can run script, and `finishOpenCursor` takes the range
    /// it made.
    @cxx
    @implementation
    public func checkOpenCursor(_ cursorType: WebCore.IndexedDB.CursorType) -> WebCore.IDBCheckResult {
        let methodName = cursorType == .KeyOnly ? "openKeyCursor" : "openCursor"
        logIndexedDB("IDBIndex::\(methodName)")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        let objectStore = m_objectStore.get()
        let transaction = objectStore.transaction()

        if m_deleted || objectStore.isDeleted() {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute '\(methodName)' on 'IDBIndex': The index or its object store has been deleted.")
                )
            )
        }

        if !transaction.isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute '\(methodName)' on 'IDBIndex': The transaction is inactive or finished.")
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
        let objectStore = m_objectStore.get()
        let transaction = objectStore.transaction()
        var rangeData = WebCore.IDBKeyRangeData(keyRange)
        // Only a value cursor widens a null bound to the minimum or maximum key.
        if cursorType == .KeyAndValue {
            if rangeData.lowerKey.isNull() {
                rangeData.lowerKey = WebCore.IDBKeyData.minimum()
            }
            if rangeData.upperKey.isNull() {
                rangeData.upperKey = WebCore.IDBKeyData.maximum()
            }
        }

        let info = WebCore.IDBCursorInfo.indexCursor(
            transaction,
            objectStoreIdentifier(of: objectStore),
            m_info.identifier(),
            rangeData,
            direction,
            cursorType
        )
        return .init(consuming: transaction.requestOpenCursor(self, info))
    }

    /// The identifier of `objectStore`.
    private func objectStoreIdentifier(of objectStore: WebCore.IDBObjectStore) -> WebCore.IDBObjectStoreIdentifier {
        // The object store is borrowed for the read, and the identifier is copied out.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe objectStore.info().pointee.identifier()
        #else
        unsafe objectStore.__infoUnsafe().pointee.identifier()
        #endif
    }
}
