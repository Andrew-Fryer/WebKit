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
internal import WebCore_Private.Core.IDBCursor
internal import WebCore_Private.Core.IDBCursorInfo
internal import WebCore_Private.Core.IDBIndex
internal import WebCore_Private.Core.IDBIterateCursorData
internal import WebCore_Private.Core.IDBKeyData
internal import WebCore_Private.Core.IDBObjectStore
internal import WebCore_Private.Core.IDBRequest
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.Logging
internal import wtf

extension WebCore.IDBCursor {
    /// Whether the cursor's source index, or the object store it reads, has been deleted.
    @cxx
    @implementation
    public func sourcesDeleted() -> Bool {
        guard let index = sourceIndex().get() else {
            return effectiveObjectStore().isDeleted()
        }
        return index.isDeleted() || index.objectStore().isDeleted()
    }

    /// Moves the cursor `count` records on, once the request, the transaction and the cursor's state allow it.
    @cxx
    @implementation
    public func advance(_ count: UInt32) -> WebCore.IDBVoidResult {
        logIndexedDB { stream in
            stream.appendUTF8("IDBCursor::advance".utf8.span)
        }
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_request.get() == nil {
            return .init(consuming: WebCore.Exception(.InvalidStateError, WTF.String()))
        }

        if count == 0 {
            return .init(
                consuming: WebCore.Exception(
                    .TypeError,
                    WTF.String(
                        """
                        Failed to execute 'advance' on 'IDBCursor': A count argument with value 0 (zero) was supplied, \
                        must be greater than 0.
                        """
                    )
                )
            )
        }

        if !transaction().isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute 'advance' on 'IDBCursor': The transaction is inactive or finished.")
                )
            )
        }

        if sourcesDeleted() {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String(
                        "Failed to execute 'advance' on 'IDBCursor': The cursor's source or effective object store has been deleted."
                    )
                )
            )
        }

        if !m_gotValue {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'advance' on 'IDBCursor': The cursor is being iterated or has iterated past its end.")
                )
            )
        }

        m_gotValue = false

        uncheckedIterateCursor(WebCore.IDBKeyData(), count)

        return .init()
    }

    /// Moves the cursor to its next record, or to the first one past `key`, once the checks of `continue()` pass.
    @cxx
    @implementation
    public func continueFunction(_ key: WebCore.IDBKeyData) -> WebCore.IDBVoidResult {
        logIndexedDB { stream in
            stream.appendUTF8("IDBCursor::continueFunction (to key ".utf8.span)
            stream.append(key.loggingString())
            stream.appendUTF8(")".utf8.span)
        }
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_request.get() == nil {
            return .init(consuming: WebCore.Exception(.InvalidStateError, WTF.String()))
        }

        if !transaction().isActive() {
            return .init(
                consuming: WebCore.Exception(
                    .TransactionInactiveError,
                    WTF.String("Failed to execute 'continue' on 'IDBCursor': The transaction is inactive or finished.")
                )
            )
        }

        if sourcesDeleted() {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String(
                        "Failed to execute 'continue' on 'IDBCursor': The cursor's source or effective object store has been deleted."
                    )
                )
            )
        }

        if !m_gotValue {
            return .init(
                consuming: WebCore.Exception(
                    .InvalidStateError,
                    WTF.String("Failed to execute 'continue' on 'IDBCursor': The cursor is being iterated or has iterated past its end.")
                )
            )
        }

        if !key.isNull() && !key.isValid() {
            return .init(
                consuming: WebCore.Exception(
                    .DataError,
                    WTF.String("Failed to execute 'continue' on 'IDBCursor': The parameter is not a valid key.")
                )
            )
        }

        if m_info.isDirectionForward() {
            if !key.isNull() && key.compare(m_keyData) <= 0 {
                return .init(
                    consuming: WebCore.Exception(
                        .DataError,
                        WTF.String(
                            "Failed to execute 'continue' on 'IDBCursor': The parameter is less than or equal to this cursor's position."
                        )
                    )
                )
            }
        } else {
            if !key.isNull() && key.compare(m_keyData) >= 0 {
                return .init(
                    consuming: WebCore.Exception(
                        .DataError,
                        WTF.String(
                            "Failed to execute 'continue' on 'IDBCursor': The parameter is greater than or equal to this cursor's position."
                        )
                    )
                )
            }
        }

        m_gotValue = false

        uncheckedIterateCursor(key, 0)

        return .init()
    }

    /// Asks the server to move the cursor `count` records past `key`, without the checks of `advance` and `continue()`.
    @cxx
    @implementation
    public func uncheckedIterateCursor(_ key: WebCore.IDBKeyData, _ count: UInt32) {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        iterateCursor(WebCore.IDBIterateCursorData(keyData: key, primaryKeyData: WebCore.IDBKeyData(), count: count, option: .Reply))
    }

    /// Asks the server to move the cursor to `key` and `primaryKey`, without the checks of `continuePrimaryKey()`.
    @cxx
    @implementation
    public func uncheckedIterateCursor(_ key: WebCore.IDBKeyData, _ primaryKey: WebCore.IDBKeyData) {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        iterateCursor(WebCore.IDBIterateCursorData(keyData: key, primaryKeyData: primaryKey, count: 0, option: .Reply))
    }

    private func iterateCursor(_ data: WebCore.IDBIterateCursorData) {
        guard let request = m_request.get() else {
            WTFCrash()
        }

        request.willIterateCursor(self)
        transaction().iterateCursor(self, data)
    }
}
