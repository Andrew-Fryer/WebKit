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
internal import WebCore_Private.Core.ClientOrigin
internal import WebCore_Private.Core.ExceptionCode
internal import WebCore_Private.Core.ExceptionOr
internal import WebCore_Private.Core.IDBConnectionProxy
internal import WebCore_Private.Core.IDBDatabaseIdentifier
internal import WebCore_Private.Core.IDBFactory
internal import WebCore_Private.Core.IDBOpenDBRequest
internal import WebCore_Private.Core.Logging
internal import WebCore_Private.Core.ScriptExecutionContext
internal import WebCore_Private.Core.SecurityOriginData
internal import wtf

// LOG_WITH_STREAM(IndexedDB, ...): writeMessage runs only while the channel is on.
func logIndexedDB(_ channel: WTFLogChannel = WebCore.LogChannel.IndexedDB(), _ writeMessage: (inout WTF.TextStream) -> Void) {
    guard channel.state != .Off else {
        return
    }
    var stream = WTF.TextStream(.SingleLine)
    writeMessage(&stream)
    WTF.logPreformatted(channel, stream.release())
}

// LOG(IndexedDB, ...): message is made only while the channel is on.
func logIndexedDB(_ message: @autoclosure () -> Swift.String) {
    logIndexedDB { stream in
        stream.appendUTF8(message().utf8.span)
    }
}

extension WebCore.IDBFactory {
    /// Returns a request that opens the database named `name`, at `version` when one is given.
    @cxx
    @implementation
    public func open(
        _ context: WebCore.ScriptExecutionContext,
        _ name: WTF.String,
        _ version: WebCore.IDBFactoryOptionalVersion
    ) -> WebCore.IDBFactoryOpenResult {
        logIndexedDB(WebCore.LogChannel.IndexedDB()) { stream in
            stream.appendUTF8("IDBFactory::open".utf8.span)
        }

        if let version = version.value, version == 0 {
            return .init(consuming: WebCore.Exception(.TypeError, WTF.String("IDBFactory.open() called with a version of 0")))
        }

        return openInternal(context, name, version.value ?? 0)
    }

    @cxx
    @implementation
    private func ensureConnectionProxy(_ context: WebCore.ScriptExecutionContext) -> WebCore.IDBConnectionProxyRef {
        if let currentProxy = context.idbConnectionProxy() {
            m_connectionProxy = .init(currentProxy)
        }
        return m_connectionProxy
    }

    private func openInternal(
        _ context: WebCore.ScriptExecutionContext,
        _ name: WTF.String,
        _ version: UInt64
    ) -> WebCore.IDBFactoryOpenResult {
        let connectionProxy = ensureConnectionProxy(context)

        if name.isNull() {
            return .init(consuming: WebCore.Exception(.TypeError, WTF.String("IDBFactory.open() called without a database name")))
        }

        if Self.shouldThrowSecurityException(context) {
            return .init(
                consuming: WebCore.Exception(.SecurityError, WTF.String("IDBFactory.open() called in an invalid security context"))
            )
        }

        let databaseIdentifier = makeDatabaseIdentifier(context, name)
        if !databaseIdentifier.isValid() {
            return .init(consuming: WebCore.Exception(.TypeError, WTF.String("IDBFactory.open() called with an invalid security origin")))
        }

        logIndexedDB(WebCore.LogChannel.IndexedDBOperations()) { stream in
            stream.appendUTF8("IDB opening database: ".utf8.span)
            stream.append(name)
            stream.appendUTF8(" ".utf8.span)
            stream.append(version)
        }

        return .init(consuming: connectionProxy.get().openDatabase(context, databaseIdentifier, version))
    }

    /// Returns a request that deletes the database named `name`.
    @cxx
    @implementation
    public func deleteDatabase(_ context: WebCore.ScriptExecutionContext, _ name: WTF.String) -> WebCore.IDBFactoryOpenResult {
        logIndexedDB(WebCore.LogChannel.IndexedDB()) { stream in
            stream.appendUTF8("IDBFactory::deleteDatabase - ".utf8.span)
            stream.append(name)
        }

        let connectionProxy = ensureConnectionProxy(context)

        if name.isNull() {
            return .init(consuming: WebCore.Exception(.TypeError, WTF.String("IDBFactory.deleteDatabase() called without a database name")))
        }

        if Self.shouldThrowSecurityException(context) {
            return .init(
                consuming: WebCore.Exception(
                    .SecurityError,
                    WTF.String("IDBFactory.deleteDatabase() called in an invalid security context")
                )
            )
        }

        let databaseIdentifier = makeDatabaseIdentifier(context, name)
        if !databaseIdentifier.isValid() {
            return .init(
                consuming: WebCore.Exception(.TypeError, WTF.String("IDBFactory.deleteDatabase() called with an invalid security origin"))
            )
        }

        logIndexedDB(WebCore.LogChannel.IndexedDBOperations()) { stream in
            stream.appendUTF8("IDB deleting database: ".utf8.span)
            stream.append(name)
        }

        return .init(consuming: connectionProxy.get().deleteDatabase(context, databaseIdentifier))
    }

    private func makeDatabaseIdentifier(_ context: WebCore.ScriptExecutionContext, _ name: WTF.String) -> WebCore.IDBDatabaseIdentifier {
        let isTransient = context.canAccessResource(.IndexedDB) == .DefaultForThirdParty
        let origin = context.storageClientOrigin()
        return WebCore.IDBDatabaseIdentifier(name, consuming: origin.clientOrigin, consuming: origin.topOrigin, isTransient)
    }
}
