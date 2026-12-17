/*
 * Copyright (C) 2016-2025 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include <WebCore/IDBConnectionToServer.h>
#include <WebCore/IDBDatabaseNameAndVersionRequest.h>
#include <WebCore/IDBIndexIdentifier.h>
#include <WebCore/IDBIndexInfo.h>
#include <WebCore/IDBKeyData.h>
#include <WebCore/IDBKeyPath.h>
#include <WebCore/IDBObjectStoreIdentifier.h>
#include <WebCore/IDBOpenDBRequest.h>
#include <WebCore/IDBResourceIdentifier.h>
#include <WebCore/IDBResultData.h>
#include <WebCore/IDBTransaction.h>
#include <WebCore/IDBValue.h>
#include <WebCore/IndexKey.h>
#include <WebCore/ScriptExecutionContext.h>
#include <WebCore/TransactionOperation.h>
#include <pal/SessionID.h>
#include <wtf/CrossThreadQueue.h>
#include <wtf/CrossThreadTask.h>
#include <wtf/Forward.h>
#include <wtf/Function.h>
#include <wtf/HashMap.h>
#include <wtf/Lock.h>
#include <wtf/MainThread.h>
#include <wtf/RefPtr.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/ThreadSafeWeakPtr.h>
#include <wtf/text/WTFString.h>

namespace WebCore {

class IDBDatabase;
class IDBDatabaseIdentifier;
class IDBError;
class IDBOpenDBRequest;
class IDBOpenRequestData;
class IDBResultData;
class IDBTransaction;
class ScriptExecutionContext;
class SecurityOrigin;

struct IDBGetRecordData;
struct IDBIterateCursorData;

namespace IDBClient {

class IDBConnectionToServer;

// A database connection the proxy delivers to, without keeping its database alive.
struct IDBConnectionProxyWeakDatabase {
    ThreadSafeWeakPtr<IDBDatabase> database;
    ScriptExecutionContextIdentifier contextIdentifier;
};

using IDBConnectionProxyActiveOperation = RefPtr<TransactionOperation>;
using IDBConnectionProxyDatabaseInfoCallback = RefPtr<IDBDatabaseNameAndVersionRequest>;
// The references the proxy hands to an origin thread: Swift stores the one it took under the lock straight
// into one of these, and the hand-off function moves it into the posted task, so that no reference of the calling
// thread outlives the hand-off (the destructors of these types assert the origin thread).
using IDBConnectionProxyOpenRequest = RefPtr<IDBOpenDBRequest>;
using IDBConnectionProxyTransaction = RefPtr<IDBTransaction>;

using IDBConnectionProxyOptionalKeyPath = std::optional<IDBKeyPath>;
using IDBConnectionProxyOptionalRecordID = std::optional<int64_t>;

// The proxy's database connections in the order a WTF HashMap of them iterates, which is the order connectionToServerLost
// closes them in; the keys function takes the map non-const so Swift does not pass a copy, whose layout can differ.
using IDBDatabaseConnectionIdentifierHashOrder = HashMap<IDBDatabaseConnectionIdentifier, bool>;
using IDBDatabaseConnectionIdentifierVector = Vector<IDBDatabaseConnectionIdentifier>;
inline void idbDatabaseConnectionIdentifierHashOrderAdd(IDBDatabaseConnectionIdentifierHashOrder& order, IDBDatabaseConnectionIdentifier identifier) { order.set(identifier, true); }
inline void idbDatabaseConnectionIdentifierHashOrderRemove(IDBDatabaseConnectionIdentifierHashOrder& order, IDBDatabaseConnectionIdentifier identifier) { order.remove(identifier); }
inline IDBDatabaseConnectionIdentifierVector idbDatabaseConnectionIdentifierHashOrderKeys(IDBDatabaseConnectionIdentifierHashOrder& order) { return copyToVector(order.keys()); }
inline size_t idbDatabaseConnectionIdentifierVectorSize(const IDBDatabaseConnectionIdentifierVector& vector) { return vector.size(); }
inline IDBDatabaseConnectionIdentifier idbDatabaseConnectionIdentifierVectorAt(const IDBDatabaseConnectionIdentifierVector& vector, size_t index) { return vector[index]; }

class SWIFT_SHARED_REFERENCE(.ref, .deref) SWIFT_RETURNED_AS_UNRETAINED_BY_DEFAULT IDBConnectionProxy final {
    WTF_MAKE_TZONE_ALLOCATED_EXPORT(IDBConnectionProxy, WEBCORE_EXPORT);
public:
    IDBConnectionProxy(IDBConnectionToServer&, PAL::SessionID);
    ~IDBConnectionProxy();

    Ref<IDBOpenDBRequest> openDatabase(ScriptExecutionContext&, const IDBDatabaseIdentifier&, uint64_t version);

    Ref<IDBOpenDBRequest> deleteDatabase(ScriptExecutionContext&, const IDBDatabaseIdentifier&);

    void createObjectStore(TransactionOperation&, const IDBObjectStoreInfo&);
    void deleteObjectStore(TransactionOperation&, const String& objectStoreName);
    void clearObjectStore(TransactionOperation&, IDBObjectStoreIdentifier);
    void createIndex(TransactionOperation&, const IDBIndexInfo&);
    void deleteIndex(TransactionOperation&, IDBObjectStoreIdentifier, const String& indexName);
    void putOrAdd(TransactionOperation&, IDBKeyData&&, const IDBValue&, const IndexIDToIndexKeyMap&, const IndexedDB::ObjectStoreOverwriteMode);
    void getRecord(TransactionOperation&, const IDBGetRecordData&);
    void getAllRecords(TransactionOperation&, const IDBGetAllRecordsData&);
    void getCount(TransactionOperation&, const IDBKeyRangeData&);
    void deleteRecord(TransactionOperation&, const IDBKeyRangeData&);
    void openCursor(TransactionOperation&, const IDBCursorInfo&);
    void iterateCursor(TransactionOperation&, const IDBIterateCursorData&);
    void renameObjectStore(TransactionOperation&, IDBObjectStoreIdentifier, const String& newName);
    void renameIndex(TransactionOperation&, IDBObjectStoreIdentifier, IDBIndexIdentifier, const String& newName);

    void didFireVersionChangeEvent(IDBDatabaseConnectionIdentifier, const IDBResourceIdentifier& requestIdentifier, const IndexedDB::ConnectionClosedOnBehalfOfServer = IndexedDB::ConnectionClosedOnBehalfOfServer::No);
    void generateIndexKeyForRecord(const IDBResourceIdentifier& requestIdentifier, const IDBIndexInfo&, const std::optional<IDBKeyPath>&, const IDBKeyData&, const IDBValue&, std::optional<int64_t> recordID);
    void didGenerateIndexKeyForRecord(const IDBResourceIdentifier& transactionIdentifier, const IDBResourceIdentifier& requestIdentifier, const WebCore::IDBIndexInfo&, const IDBKeyData&, const IndexKey&, std::optional<int64_t> recordID);

    void openDBRequestCancelled(const IDBOpenRequestData&);

    void establishTransaction(IDBTransaction&);
    void commitTransaction(IDBTransaction&, uint64_t handledRequestResultsCount);
    void abortTransaction(IDBTransaction&);

    void didFinishHandlingVersionChangeTransaction(IDBDatabaseConnectionIdentifier, IDBTransaction&);
    void databaseConnectionPendingClose(IDBDatabase&);
    void databaseConnectionClosed(IDBDatabase&);

    void abortOpenAndUpgradeNeeded(IDBDatabaseConnectionIdentifier, const std::optional<IDBResourceIdentifier>& transactionIdentifier);

    IDBConnectionIdentifier serverConnectionIdentifier() const { return m_serverConnectionIdentifier; }

    NODELETE bool isValid() const;

    NODELETE SWIFT_UNSAFE void ref();
    SWIFT_UNSAFE WEBCORE_EXPORT void deref();

    void getAllDatabaseNamesAndVersions(ScriptExecutionContext&, Function<void(std::optional<Vector<IDBDatabaseNameAndVersion>>&&)>&&);
    void didGetAllDatabaseNamesAndVersions(const IDBResourceIdentifier&, std::optional<Vector<IDBDatabaseNameAndVersion>>&&);

    void registerDatabaseConnection(IDBDatabase&, ScriptExecutionContextIdentifier);
    void unregisterDatabaseConnection(IDBDatabaseConnectionIdentifier);

    void forgetActiveOperations(const Vector<Ref<TransactionOperation>>&);
    void forgetTransaction(IDBTransaction& transaction) { forgetTransactionRecords(transaction.info().identifier()); }
    void abortActivitiesForCurrentThread();
    void setContextSuspended(ScriptExecutionContext& currentContext, bool isContextSuspended);

    NODELETE PAL::SessionID sessionID() const;

private:
    void saveOperation(TransactionOperation& operation) { addActiveOperation(operation, operation.identifier()); }
    void addActiveOperation(TransactionOperation&, IDBResourceIdentifier);
    void forgetActiveOperation(IDBResourceIdentifier);
    void forgetTransactionRecords(IDBResourceIdentifier);

    static uint64_t createState();
    static void destroyState(uint64_t);
    void addOpenDBRequest(IDBOpenDBRequest&, IDBResourceIdentifier);
    void addPendingTransaction(IDBTransaction&, IDBResourceIdentifier);
    void addCommittingTransaction(IDBTransaction&, IDBResourceIdentifier);
    void addAbortingTransaction(IDBTransaction&, IDBResourceIdentifier);
    void addDatabaseInfoCallback(IDBDatabaseNameAndVersionRequest&, IDBResourceIdentifier);
    void addDatabaseConnection(IDBDatabaseConnectionIdentifier, IDBConnectionProxyWeakDatabase);
    void dispatchGenerateIndexKeyForRecord(IDBResourceIdentifier, IDBIndexInfo, IDBConnectionProxyOptionalKeyPath, IDBKeyData, IDBValue, IDBConnectionProxyOptionalRecordID);
    IDBConnectionProxyDatabaseInfoCallback takeDatabaseInfoCallback(IDBResourceIdentifier);

    void completeOpenDBRequest(IDBConnectionProxyOpenRequest&, const IDBResultData&);
    bool fireVersionChangeEventOnContextThread(const IDBConnectionProxyWeakDatabase&, IDBDatabaseConnectionIdentifier, const IDBResourceIdentifier& requestIdentifier, uint64_t requestedVersion);
    static void generateIndexKeyForRecordOnContextThread(TransactionOperation&, const IDBResourceIdentifier&, const IDBIndexInfo&, const IDBConnectionProxyOptionalKeyPath&, const IDBKeyData&, const IDBValue&, IDBConnectionProxyOptionalRecordID);
    static bool connectionToServerLostOnContextThread(const IDBConnectionProxyWeakDatabase&, const IDBError&);
    static bool didCloseFromServerOnContextThread(const IDBConnectionProxyWeakDatabase&, const IDBError&);
    static void setContextSuspendedIfInContext(const IDBConnectionProxyWeakDatabase&, ScriptExecutionContext&, bool isContextSuspended);

    static bool canAccessOriginThread(IDBOpenDBRequest& request) { return canCurrentThreadAccessThreadLocalData(request.originThread()); }
    static bool isOnCurrentThread(IDBOpenDBRequest& request) { return &request.originThread() == &Thread::currentSingleton(); }
    static bool isOnCurrentThread(IDBTransaction& transaction) { return &transaction.originThread() == &Thread::currentSingleton(); }
    static bool isOnCurrentThread(IDBDatabaseNameAndVersionRequest& request) { return &request.originThread() == &Thread::currentSingleton(); }
    static bool isOnCurrentThread(TransactionOperation& operation) { return &operation.originThread() == &Thread::currentSingleton(); }
    static void setContextSuspendedIfInContext(IDBOpenDBRequest&, ScriptExecutionContext&, bool isContextSuspended);

    // Out of line: performCallbackOnOriginThread is in IDBActiveDOMObjectInlines.h, a project header.
    // The RefPtr overloads take over the taken reference, as the C++ passed WTF::move(ref) into the posted task;
    // the IDBOpenDBRequest& overloads are called under the lock when off-origin-thread so the map retains a ref.
    static void requestFailedOnOriginThread(IDBOpenDBRequest&, const IDBError&);
    static void requestBlockedOnOriginThread(IDBOpenDBRequest&, uint64_t oldVersion, uint64_t newVersion);
    static void didStartOnOriginThread(IDBConnectionProxyTransaction&, const IDBError&);
    static void didCommitOnOriginThread(IDBConnectionProxyTransaction&, const IDBError&);
    static void didAbortOnOriginThread(IDBConnectionProxyTransaction&, const IDBError&);
    static void databaseNamesUnavailableOnOriginThread(IDBConnectionProxyDatabaseInfoCallback&);
    static void completeOnOriginThread(TransactionOperation&, const IDBResultData&);
    static void completeTakenOnOriginThread(IDBConnectionProxyActiveOperation&, const IDBResultData&);

    // What a worker's teardown delivers to the activities it removes.
    static void requestRemoved(IDBOpenDBRequest& request) { request.requestCompleted(IDBResultData::error(request.resourceIdentifier(), IDBError { ExceptionCode::InvalidStateError, "Request is removed"_s })); }
    static void pendingTransactionRemoved(IDBTransaction& transaction) { transaction.didStart(IDBError { ExceptionCode::InvalidStateError, "Transaction is removed"_s }); }
    static void committingTransactionRemoved(IDBTransaction& transaction) { transaction.didCommit(IDBError { ExceptionCode::InvalidStateError, "Transaction is removed"_s }); }
    static void abortingTransactionRemoved(IDBTransaction& transaction) { transaction.didAbort(IDBError { ExceptionCode::InvalidStateError, "Transaction is removed"_s }); }
    static void operationRemoved(TransactionOperation& operation) { operation.transitionToCompleteOnThisThread(IDBResultData::error(operation.identifier(), IDBError { ExceptionCode::InvalidStateError, "Operation is removed"_s })); }
    static void databaseInfoCallbackRemoved(IDBDatabaseNameAndVersionRequest& request) { request.complete(std::nullopt); }

    template<typename... Parameters, typename... Arguments>
    void callConnectionOnMainThread(void (IDBConnectionToServer::*method)(Parameters...), Arguments&&... arguments)
    {
        if (isMainThread())
            (m_connectionToServer.get().*method)(std::forward<Arguments>(arguments)...);
        else
            postMainThreadTask(m_connectionToServer.get(), method, arguments...);
    }

    template<typename... Arguments>
    void postMainThreadTask(Arguments&&... arguments)
    {
        auto task = createCrossThreadTask(arguments...);
        m_mainThreadQueue.append(WTF::move(task));

        scheduleMainThreadTasks();
    }

    void scheduleMainThreadTasks();
    void handleMainThreadTasks();

    const CheckedRef<IDBConnectionToServer> m_connectionToServer;
    IDBConnectionIdentifier m_serverConnectionIdentifier;

    const uint64_t m_stateKey { createState() };
    Lock m_mainThreadTaskLock;

    CrossThreadQueue<CrossThreadTask> m_mainThreadQueue;
    bool m_hasScheduledMainThreadTasks WTF_GUARDED_BY_LOCK(m_mainThreadTaskLock) { false };
    PAL::SessionID m_sessionID;
} SWIFT_PRIVATE_FILEID("WebCore/IDBConnectionProxy.swift");

} // namespace IDBClient
} // namespace WebCore
