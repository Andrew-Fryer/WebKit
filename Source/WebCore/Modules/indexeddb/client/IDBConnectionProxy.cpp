/*
 * Copyright (C) 2016 Apple Inc. All rights reserved.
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

#include "config.h"
#include "IDBConnectionProxy.h"

#include "IDBActiveDOMObjectInlines.h"
#include "IDBCursorInfo.h"
#include "IDBDatabase.h"
#include "IDBDatabaseNameAndVersion.h"
#include "IDBDatabaseNameAndVersionRequest.h"
#include "IDBGetRecordData.h"
#include "IDBIterateCursorData.h"
#include "IDBKeyRangeData.h"
#include "IDBOpenDBRequest.h"
#include "IDBOpenRequestData.h"
#include "IDBRequestData.h"
#include "IDBResultData.h"
#include "ScriptExecutionContext.h"
#include "SecurityOrigin.h"
#include "TransactionOperation.h"
#include <wtf/Borrow.h>
#include <wtf/MainThread.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebCore::IDBClient {

WTF_MAKE_TZONE_ALLOCATED_IMPL(IDBConnectionProxy);

IDBConnectionProxy::IDBConnectionProxy(IDBConnectionToServer& connection, PAL::SessionID sessionID)
    : m_connectionToServer(connection)
    , m_serverConnectionIdentifier(connection.identifier())
    , m_sessionID(sessionID)
{
    ASSERT(isMainThread());
}

IDBConnectionProxy::~IDBConnectionProxy()
{
    destroyState(m_stateKey);
}

void IDBConnectionProxy::ref()
{
    m_connectionToServer->ref();
}

bool IDBConnectionProxy::isValid() const
{
    return m_connectionToServer->isValid();
}

void IDBConnectionProxy::deref()
{
    m_connectionToServer->deref();
}

PAL::SessionID IDBConnectionProxy::sessionID() const
{
    return m_sessionID;
}

Ref<IDBOpenDBRequest> IDBConnectionProxy::openDatabase(ScriptExecutionContext& context, const IDBDatabaseIdentifier& databaseIdentifier, uint64_t version)
{
    Ref request = IDBOpenDBRequest::createOpenRequest(context, *this, databaseIdentifier, version);
    addOpenDBRequest(request, request->resourceIdentifier());

    callConnectionOnMainThread(&IDBConnectionToServer::openDatabase, IDBOpenRequestData(*this, request));

    return request;
}

Ref<IDBOpenDBRequest> IDBConnectionProxy::deleteDatabase(ScriptExecutionContext& context, const IDBDatabaseIdentifier& databaseIdentifier)
{
    Ref request = IDBOpenDBRequest::createDeleteRequest(context, *this, databaseIdentifier);
    addOpenDBRequest(request, request->resourceIdentifier());

    callConnectionOnMainThread(&IDBConnectionToServer::deleteDatabase, IDBOpenRequestData(*this, request));

    return request;
}

void IDBConnectionProxy::createObjectStore(TransactionOperation& operation, const IDBObjectStoreInfo& info)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::createObjectStore, requestData, info);
}

void IDBConnectionProxy::renameObjectStore(TransactionOperation& operation, IDBObjectStoreIdentifier objectStoreIdentifier, const String& newName)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::renameObjectStore, requestData, objectStoreIdentifier, newName);
}

void IDBConnectionProxy::renameIndex(TransactionOperation& operation, IDBObjectStoreIdentifier objectStoreIdentifier, IDBIndexIdentifier indexIdentifier, const String& newName)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::renameIndex, requestData, objectStoreIdentifier, indexIdentifier, newName);
}

void IDBConnectionProxy::deleteObjectStore(TransactionOperation& operation, const String& objectStoreName)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::deleteObjectStore, requestData, objectStoreName);
}

void IDBConnectionProxy::clearObjectStore(TransactionOperation& operation, IDBObjectStoreIdentifier objectStoreIdentifier)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::clearObjectStore, requestData, objectStoreIdentifier);
}

void IDBConnectionProxy::createIndex(TransactionOperation& operation, const IDBIndexInfo& info)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::createIndex, requestData, info);
}

void IDBConnectionProxy::deleteIndex(TransactionOperation& operation, IDBObjectStoreIdentifier objectStoreIdentifier, const String& indexName)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::deleteIndex, requestData, WTF::move(objectStoreIdentifier), indexName);
}

void IDBConnectionProxy::putOrAdd(TransactionOperation& operation, IDBKeyData&& keyData, const IDBValue& value, const IndexIDToIndexKeyMap& indexKeys, const IndexedDB::ObjectStoreOverwriteMode mode)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::putOrAdd, requestData, keyData, value, indexKeys, mode);
}

void IDBConnectionProxy::getRecord(TransactionOperation& operation, const IDBGetRecordData& getRecordData)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::getRecord, requestData, getRecordData);
}

void IDBConnectionProxy::getAllRecords(TransactionOperation& operation, const IDBGetAllRecordsData& getAllRecordsData)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::getAllRecords, requestData, getAllRecordsData);
}

void IDBConnectionProxy::getCount(TransactionOperation& operation, const IDBKeyRangeData& keyRange)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::getCount, requestData, keyRange);
}

void IDBConnectionProxy::deleteRecord(TransactionOperation& operation, const IDBKeyRangeData& keyRange)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::deleteRecord, requestData, keyRange);
}

void IDBConnectionProxy::openCursor(TransactionOperation& operation, const IDBCursorInfo& info)
{
    const IDBRequestData requestData { operation };
    saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::openCursor, requestData, info);
}

void IDBConnectionProxy::iterateCursor(TransactionOperation& operation, const IDBIterateCursorData& data)
{
    const IDBRequestData requestData { operation };
    if (data.option != IndexedDB::CursorIterateOption::DoNotReply)
        saveOperation(operation);

    callConnectionOnMainThread(&IDBConnectionToServer::iterateCursor, requestData, data);
}

void IDBConnectionProxy::abortOpenAndUpgradeNeeded(IDBDatabaseConnectionIdentifier databaseConnectionIdentifier, const std::optional<IDBResourceIdentifier>& transactionIdentifier)
{
    callConnectionOnMainThread(&IDBConnectionToServer::abortOpenAndUpgradeNeeded, databaseConnectionIdentifier, transactionIdentifier);
}

void IDBConnectionProxy::didFireVersionChangeEvent(IDBDatabaseConnectionIdentifier databaseConnectionIdentifier, const IDBResourceIdentifier& requestIdentifier, IndexedDB::ConnectionClosedOnBehalfOfServer connectionClosed)
{
    callConnectionOnMainThread(&IDBConnectionToServer::didFireVersionChangeEvent, databaseConnectionIdentifier, requestIdentifier, connectionClosed);
}

void IDBConnectionProxy::generateIndexKeyForRecord(const IDBResourceIdentifier& requestIdentifier, const IDBIndexInfo& indexInfo, const std::optional<IDBKeyPath>& keyPath, const IDBKeyData& key, const IDBValue& value, std::optional<int64_t> recordID)
{
    dispatchGenerateIndexKeyForRecord(requestIdentifier, indexInfo, keyPath, key, value, recordID);
}

void IDBConnectionProxy::generateIndexKeyForRecordOnContextThread(TransactionOperation& operation, const IDBResourceIdentifier& requestIdentifier, const IDBIndexInfo& indexInfo, const IDBConnectionProxyOptionalKeyPath& keyPath, const IDBKeyData& key, const IDBValue& value, IDBConnectionProxyOptionalRecordID recordID)
{
    auto contextIdentifier = operation.scriptExecutionContextIdentifier();
    if (!contextIdentifier)
        return;

    ScriptExecutionContext::ensureOnContextThreadForCrossThreadTask(*contextIdentifier, createCrossThreadTask(operation.transaction(), &IDBTransaction::generateIndexKeyForRecord, requestIdentifier, indexInfo, keyPath, key, value, recordID));
}

void IDBConnectionProxy::didGenerateIndexKeyForRecord(const IDBResourceIdentifier& transactionIdentifier, const IDBResourceIdentifier& requestIdentifier, const IDBIndexInfo& indexInfo, const IDBKeyData& key, const IndexKey& indexKey, std::optional<int64_t> recordID)
{
    callConnectionOnMainThread(&IDBConnectionToServer::didGenerateIndexKeyForRecord, transactionIdentifier, requestIdentifier, indexInfo, key, indexKey, recordID);
}

void IDBConnectionProxy::openDBRequestCancelled(const IDBOpenRequestData& requestData)
{
    callConnectionOnMainThread(&IDBConnectionToServer::openDBRequestCancelled, requestData);
}

void IDBConnectionProxy::establishTransaction(IDBTransaction& transaction)
{
    addPendingTransaction(transaction, transaction.info().identifier());

    callConnectionOnMainThread(&IDBConnectionToServer::establishTransaction, transaction.database().databaseConnectionIdentifier(), transaction.info());
}

void IDBConnectionProxy::commitTransaction(IDBTransaction& transaction, uint64_t handledRequestResultsCount)
{
    addCommittingTransaction(transaction, transaction.info().identifier());

    callConnectionOnMainThread(&IDBConnectionToServer::commitTransaction, transaction.info().identifier(), handledRequestResultsCount);
}

void IDBConnectionProxy::abortTransaction(IDBTransaction& transaction)
{
    addAbortingTransaction(transaction, transaction.info().identifier());

    callConnectionOnMainThread(&IDBConnectionToServer::abortTransaction, transaction.info().identifier());
}

void IDBConnectionProxy::didFinishHandlingVersionChangeTransaction(IDBDatabaseConnectionIdentifier databaseConnectionIdentifier, IDBTransaction& transaction)
{
    callConnectionOnMainThread(&IDBConnectionToServer::didFinishHandlingVersionChangeTransaction, databaseConnectionIdentifier, transaction.info().identifier());
}

void IDBConnectionProxy::databaseConnectionPendingClose(IDBDatabase& database)
{
    callConnectionOnMainThread(&IDBConnectionToServer::databaseConnectionPendingClose, database.databaseConnectionIdentifier());
}

void IDBConnectionProxy::databaseConnectionClosed(IDBDatabase& database)
{
    callConnectionOnMainThread(&IDBConnectionToServer::databaseConnectionClosed, database.databaseConnectionIdentifier());
}

void IDBConnectionProxy::completeOpenDBRequest(IDBConnectionProxyOpenRequest& taken, const IDBResultData& resultData)
{
    // Takes over the only reference of the calling thread, as the C++ did with request.releaseNonNull().
    RefPtr request = WTF::move(taken);
    if (!request)
        return;

    auto& object = *request;
    if (object.isContextSuspended() && resultData.type() == IDBResultType::OpenDatabaseUpgradeNeeded) {
        abortOpenAndUpgradeNeeded(resultData.databaseConnectionIdentifier(), resultData.transactionInfo().identifier());
        auto result = IDBResultData::error(resultData.requestIdentifier(), IDBError { ExceptionCode::UnknownError, "Version change transaction on cached page is aborted to unblock other connections"_s });
        object.performCallbackOnOriginThread(request.releaseNonNull(), &IDBOpenDBRequest::requestCompleted, result);
        return;
    }

    object.performCallbackOnOriginThread(request.releaseNonNull(), &IDBOpenDBRequest::requestCompleted, resultData);
}

void IDBConnectionProxy::completeOnOriginThread(TransactionOperation& operation, const IDBResultData& resultData)
{
    if (canCurrentThreadAccessThreadLocalData(operation.originThread())) {
        operation.transitionToCompleteOnThisThread(resultData);
        return;
    }

    operation.transitionToComplete(resultData, &operation);
}

void IDBConnectionProxy::completeTakenOnOriginThread(IDBConnectionProxyActiveOperation& taken, const IDBResultData& resultData)
{
    // Takes over the only reference of the calling thread, as the C++ completeOperation did with WTF::move(operation).
    RefPtr operation = WTF::move(taken);
    if (!operation)
        return;

    if (canCurrentThreadAccessThreadLocalData(operation->originThread())) {
        operation->transitionToCompleteOnThisThread(resultData);
        return;
    }

    operation->transitionToComplete(resultData, WTF::move(operation));
}

void IDBConnectionProxy::requestFailedOnOriginThread(IDBOpenDBRequest& request, const IDBError& error)
{
    request.performCallbackOnOriginThread(Ref { request }, &IDBOpenDBRequest::requestCompleted, IDBResultData::error(request.resourceIdentifier(), error));
}

void IDBConnectionProxy::requestBlockedOnOriginThread(IDBOpenDBRequest& request, uint64_t oldVersion, uint64_t newVersion)
{
    request.performCallbackOnOriginThread(Ref { request }, &IDBOpenDBRequest::requestBlocked, oldVersion, newVersion);
}

void IDBConnectionProxy::didStartOnOriginThread(IDBConnectionProxyTransaction& taken, const IDBError& error)
{
    RefPtr transaction = WTF::move(taken);
    if (!transaction)
        return;

    auto& object = *transaction;
    object.performCallbackOnOriginThread(transaction.releaseNonNull(), &IDBTransaction::didStart, error);
}

void IDBConnectionProxy::didCommitOnOriginThread(IDBConnectionProxyTransaction& taken, const IDBError& error)
{
    RefPtr transaction = WTF::move(taken);
    if (!transaction)
        return;

    auto& object = *transaction;
    object.performCallbackOnOriginThread(transaction.releaseNonNull(), &IDBTransaction::didCommit, error);
}

void IDBConnectionProxy::didAbortOnOriginThread(IDBConnectionProxyTransaction& taken, const IDBError& error)
{
    RefPtr transaction = WTF::move(taken);
    if (!transaction)
        return;

    auto& object = *transaction;
    object.performCallbackOnOriginThread(transaction.releaseNonNull(), &IDBTransaction::didAbort, error);
}

void IDBConnectionProxy::databaseNamesUnavailableOnOriginThread(IDBConnectionProxyDatabaseInfoCallback& taken)
{
    RefPtr request = WTF::move(taken);
    if (!request)
        return;

    auto& object = *request;
    object.performCallbackOnOriginThread(request.releaseNonNull(), &IDBDatabaseNameAndVersionRequest::complete, std::optional<Vector<IDBDatabaseNameAndVersion>> { });
}

bool IDBConnectionProxy::fireVersionChangeEventOnContextThread(const IDBConnectionProxyWeakDatabase& weakDatabase, IDBDatabaseConnectionIdentifier databaseConnectionIdentifier, const IDBResourceIdentifier& requestIdentifier, uint64_t requestedVersion)
{
    RefPtr database = weakDatabase.database;
    if (!database)
        return false;

    if (database->isContextSuspended()) {
        didFireVersionChangeEvent(databaseConnectionIdentifier, requestIdentifier, IndexedDB::ConnectionClosedOnBehalfOfServer::Yes);
        ScriptExecutionContext::ensureOnContextThreadForCrossThreadTask(weakDatabase.contextIdentifier, createCrossThreadTask(*database,  &IDBDatabase::connectionToServerLost, IDBError { ExceptionCode::UnknownError, "Connection on cached page closed to unblock other connections"_s }));
        return true;
    }

    ScriptExecutionContext::ensureOnContextThreadForCrossThreadTask(weakDatabase.contextIdentifier, createCrossThreadTask(*database,  &IDBDatabase::fireVersionChangeEvent, requestIdentifier, requestedVersion));
    return true;
}

bool IDBConnectionProxy::connectionToServerLostOnContextThread(const IDBConnectionProxyWeakDatabase& weakDatabase, const IDBError& error)
{
    RefPtr database = weakDatabase.database;
    if (database)
        ScriptExecutionContext::ensureOnContextThreadForCrossThreadTask(weakDatabase.contextIdentifier, createCrossThreadTask(*database,  &IDBDatabase::connectionToServerLost, error));
    return !!database;
}

bool IDBConnectionProxy::didCloseFromServerOnContextThread(const IDBConnectionProxyWeakDatabase& weakDatabase, const IDBError& error)
{
    RefPtr database = weakDatabase.database;
    if (database)
        ScriptExecutionContext::ensureOnContextThreadForCrossThreadTask(weakDatabase.contextIdentifier, createCrossThreadTask(*database,  &IDBDatabase::didCloseFromServer, error));
    return !!database;
}

void IDBConnectionProxy::setContextSuspendedIfInContext(const IDBConnectionProxyWeakDatabase& weakDatabase, ScriptExecutionContext& context, bool isContextSuspended)
{
    // Checked before a strong reference is taken: a database of another context must not be released last by this thread.
    if (weakDatabase.contextIdentifier != context.identifier())
        return;
    if (RefPtr database = weakDatabase.database.get())
        database->setIsContextSuspended(isContextSuspended);
}

void IDBConnectionProxy::setContextSuspendedIfInContext(IDBOpenDBRequest& request, ScriptExecutionContext& context, bool isContextSuspended)
{
    if (request.scriptExecutionContext() == &context)
        request.setIsContextSuspended(isContextSuspended);
}

void IDBConnectionProxy::scheduleMainThreadTasks()
{
    Locker locker { m_mainThreadTaskLock };
    if (m_hasScheduledMainThreadTasks)
        return;

    m_hasScheduledMainThreadTasks = true;
    callOnMainThread([protectedThis = Ref { *this }] {
        protectedThis->handleMainThreadTasks();
    });
}

void IDBConnectionProxy::handleMainThreadTasks()
{
    {
        Locker locker { m_mainThreadTaskLock };
        ASSERT(m_hasScheduledMainThreadTasks);
        m_hasScheduledMainThreadTasks = false;
    }

    while (auto task = m_mainThreadQueue.tryGetMessage())
        task->performTask();
}

void IDBConnectionProxy::getAllDatabaseNamesAndVersions(ScriptExecutionContext& context, Function<void(std::optional<Vector<IDBDatabaseNameAndVersion>>&&)>&& callback)
{
    auto origin = context.storageClientOrigin();

    RefPtr<IDBDatabaseNameAndVersionRequest> request;
    auto newRequest = IDBDatabaseNameAndVersionRequest::create(context, *this, WTF::move(callback));
    request = newRequest.ptr();
    addDatabaseInfoCallback(newRequest, newRequest->resourceIdentifier());

    callConnectionOnMainThread(&IDBConnectionToServer::getAllDatabaseNamesAndVersions, request->resourceIdentifier(), origin);
}

void IDBConnectionProxy::didGetAllDatabaseNamesAndVersions(const IDBResourceIdentifier& requestIdentifier, std::optional<Vector<IDBDatabaseNameAndVersion>>&& databases)
{
    RefPtr request = takeDatabaseInfoCallback(requestIdentifier);
    if (!request)
        return;

    request->performCallbackOnOriginThread(request.releaseNonNull(), &IDBDatabaseNameAndVersionRequest::complete, WTF::move(databases));
}

void IDBConnectionProxy::registerDatabaseConnection(IDBDatabase& database, ScriptExecutionContextIdentifier identifier)
{
    addDatabaseConnection(database.databaseConnectionIdentifier(), IDBConnectionProxyWeakDatabase { &database, identifier });
}

void IDBConnectionProxy::forgetActiveOperations(const Vector<Ref<TransactionOperation>>& operations)
{
    for (auto& operation : borrow(operations))
        forgetActiveOperation(operation->identifier());
}

} // namespace WebCore::IDBClient
