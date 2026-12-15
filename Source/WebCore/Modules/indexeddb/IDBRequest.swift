// Copyright (C) 2015-2017 Apple Inc. All rights reserved.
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
internal import WebCore_Private.Core.EventTargetInterfaces
internal import WebCore_Private.Core.ExceptionCode
internal import WebCore_Private.Core.IDBConnectionProxy
internal import WebCore_Private.Core.IDBError
internal import WebCore_Private.Core.IDBOpenDBRequest
internal import WebCore_Private.Core.IDBOpenRequestData
internal import WebCore_Private.Core.IDBRequest
internal import WebCore_Private.Core.IDBResultData
internal import WebCore_Private.Core.IDBTransaction
internal import WebCore_Private.Core.IndexedDB
internal import WebCore_Private.Core.Logging
internal import wtf

extension WebCore.IDBRequest {
    /// Makes `transaction`, a version change transaction that is still running, the transaction of this open request.
    @cxx
    @implementation
    public func setVersionChangeTransaction(_ transaction: WebCore.IDBTransaction) {
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).
        assert(m_transaction.get() == nil)
        assert(transaction.isVersionChange())
        assert(!transaction.isFinishedOrFinishing())

        m_transaction = .init(transaction)
    }

    /// The request's event target interface.
    @cxx
    @implementation
    public func eventTargetInterface() -> WebCore.EventTargetInterfaceType {
        .IDBRequest
    }

    /// Cancels the request as its context stops.
    @cxx
    @implementation
    public func cancelForStop() {
        // The base IDBRequest class has nothing additional to do here.
    }

    /// The record type a get request on an object store asked for.
    @cxx
    @implementation
    public func requestedObjectStoreRecordType() -> WebCore.IndexedDB.ObjectStoreRecordType {
        m_requestedObjectStoreRecordType
    }

    /// The record type a get request on an index asked for.
    @cxx
    @implementation
    public func requestedIndexRecordType() -> WebCore.IndexedDB.IndexRecordType {
        m_requestedIndexRecordType
    }

    /// Ends the pending activity a cursor iteration holds, once the transaction is finishing.
    @cxx
    @implementation
    public func transactionTransitionedToFinishing() {
        guard case .CursorIteration = m_pendingActivity else {
            return
        }

        m_pendingActivity = .None
    }

    /// Aborts the transaction when a handler of an event this request did not dispatch threw.
    @cxx
    @implementation
    public func uncaughtExceptionInEventHandler() {
        logIndexedDB("IDBRequest::uncaughtExceptionInEventHandler")
        // FIXME: Assert that this runs on the origin thread once Swift imports originThread() (rdar://186220315).

        if m_eventBeingDispatched.get() != nil {
            m_hasUncaughtException = true
            return
        }

        guard let transaction = m_transaction.get(), m_idbError.code().value != .AbortError else {
            return
        }

        let message = WTF.String("IDBTransaction will abort due to uncaught exception in an event handler")
        transaction.abortDueToFailedRequest(WebCore.DOMException.create(.AbortError, message).get())
    }
}

// IDBRequest's protected members import as private to IDBRequest, so its subclass's members reach them through these.
// FIXME: Call the members directly, without casting self to IDBRequest, once Swift imports protected members for a subclass.
extension WebCore.IDBRequest {
    fileprivate func hideTransactionFromDOM() {
        setShouldExposeTransactionToDOM(false)
    }

    fileprivate func openRequestConnectionProxy() -> WebCore.IDBClient.IDBConnectionProxy {
        // The proxy is borrowed from this request, which outlives the call: the result is used only within the caller's statement.
        unsafe connectionProxy()
    }
}

extension WebCore.IDBOpenDBRequest {
    /// Tells the server this open request is cancelled, as its context stops.
    @cxx
    @implementation
    override public func cancelForStop() {
        let connectionProxy = (self as WebCore.IDBRequest).openRequestConnectionProxy()
        connectionProxy.openDBRequestCancelled(WebCore.IDBOpenRequestData(connectionProxy, self))
    }

    @cxx
    @implementation
    override public func eventTargetInterface() -> WebCore.EventTargetInterfaceType {
        .IDBOpenDBRequest
    }

    /// Hides the version change transaction from script once it has finished.
    @cxx
    @implementation
    public func versionChangeTransactionDidFinish() {
        // 3.3.7 "versionchange" transaction steps
        // When the transaction is finished, after firing complete/abort on the transaction, immediately set request's
        // transaction property to null.
        (self as WebCore.IDBRequest).hideTransactionFromDOM()
    }

    /// Records whether the request's context is suspended; a blocked request is cancelled, so it does not block others.
    @cxx
    @implementation
    public func setIsContextSuspended(_ isContextSuspended: Bool) {
        m_isContextSuspended = isContextSuspended

        // If this request is blocked, it means this request is being processed on the server.
        // The client needs to actively stop the request so it doesn't blocks the processing of subsequent requests.
        if !m_isBlocked {
            return
        }

        let connectionProxy = (self as WebCore.IDBRequest).openRequestConnectionProxy()
        let requestData = WebCore.IDBOpenRequestData(connectionProxy, self)
        connectionProxy.openDBRequestCancelled(requestData)
        let result = WebCore.IDBResultData.error(
            requestData.requestIdentifier(),
            WebCore.IDBError(
                .init(WebCore.ExceptionCode.UnknownError),
                WTF.String("Blocked open request on cached page is aborted to unblock other requests")
            )
        )
        requestCompleted(result)
    }
}
