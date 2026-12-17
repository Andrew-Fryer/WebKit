/*
 * Copyright (C) 2015 Apple Inc. All rights reserved.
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
#include "IDBIndex.h"

#include "ContextDestructionObserverInlines.h"
#include "ExceptionOr.h"
#include "IDBBindingUtilities.h"
#include "IDBCursor.h"
#include "IDBCursorDirection.h"
#include "IDBDatabase.h"
#include "IDBGetAllOptions.h"
#include "IDBKeyRangeData.h"
#include "IDBObjectStore.h"
#include "IDBRequest.h"
#include "IDBTransaction.h"
#include "Logging.h"
#include "WebCoreOpaqueRoot.h"
#include <JavaScriptCore/HeapInlines.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/MakeString.h>

namespace WebCore {
using namespace JSC;

WTF_MAKE_TZONE_ALLOCATED_IMPL(IDBIndex);

UniqueRef<IDBIndex> IDBIndex::create(ScriptExecutionContext& context, const IDBIndexInfo& info, IDBObjectStore& objectStore)
{
    auto result = UniqueRef(*new IDBIndex(context, info, objectStore));
    result->suspendIfNeeded();
    return result;
}

IDBIndex::IDBIndex(ScriptExecutionContext& context, const IDBIndexInfo& info, IDBObjectStore& objectStore)
    : ActiveDOMObject(&context)
    , m_info(info)
    , m_originalInfo(info)
    , m_objectStore(objectStore)
{
    ASSERT(canCurrentThreadAccessThreadLocalData(m_objectStore->transaction().database().originThread()));
}

IDBIndex::~IDBIndex()
{
    RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(protect(m_objectStore->transaction().database())->originThread()));
}

bool IDBIndex::virtualHasPendingActivity() const
{
    return m_objectStore->hasPendingActivity();
}

const String& IDBIndex::name() const
{
    ASSERT(canCurrentThreadAccessThreadLocalData(m_objectStore->transaction().database().originThread()));
    return m_info.name();
}

ExceptionOr<void> IDBIndex::setName(const String& name)
{
    Ref transaction = m_objectStore->transaction();
    RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(transaction->database().originThread()));

    if (m_deleted)
        return Exception { ExceptionCode::InvalidStateError, "Failed set property 'name' on 'IDBIndex': The index has been deleted."_s };

    if (m_objectStore->isDeleted())
        return Exception { ExceptionCode::InvalidStateError, "Failed set property 'name' on 'IDBIndex': The index's object store has been deleted."_s };

    if (!transaction->isVersionChange())
        return Exception { ExceptionCode::InvalidStateError, "Failed set property 'name' on 'IDBIndex': The index's transaction is not a version change transaction."_s };

    if (!transaction->isActive())
        return Exception { ExceptionCode::TransactionInactiveError, "Failed set property 'name' on 'IDBIndex': The index's transaction is not active."_s };

    if (m_info.name() == name)
        return { };

    if (m_objectStore->info().hasIndex(name))
        return Exception { ExceptionCode::ConstraintError, makeString("Failed set property 'name' on 'IDBIndex': The owning object store already has an index named '"_s, name, "'."_s) };

    transaction->database().renameIndex(*this, name);
    m_info.rename(name);

    return { };
}

IDBObjectStore& IDBIndex::objectStore()
{
    ASSERT(canCurrentThreadAccessThreadLocalData(m_objectStore->transaction().database().originThread()));
    return m_objectStore;
}

const IDBKeyPath& IDBIndex::keyPath() const
{
    ASSERT(canCurrentThreadAccessThreadLocalData(m_objectStore->transaction().database().originThread()));
    return m_info.keyPath();
}

void IDBIndex::rollbackInfoForVersionChangeAbort()
{
    RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(protect(m_objectStore->transaction().database())->originThread()));

    // Only rollback to the original info if this index still exists in the rolled-back database info.
    auto* objectStoreInfo = m_objectStore->transaction().database().info().infoForExistingObjectStore(m_objectStore->info().identifier());
    if (!objectStoreInfo)
        return;

    if (!objectStoreInfo->hasIndex(m_info.identifier())) {
        m_deleted = true;
        return;
    }

    m_info = m_originalInfo;
    m_deleted = false;
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::doOpenCursor(IDBCursorDirection direction, IndexedDB::CursorType cursorType, NOESCAPE const Function<ExceptionOr<RefPtr<IDBKeyRange>>()>& function)
{
    Ref protectedTransaction { m_objectStore->transaction() };
    RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(protectedTransaction->database().originThread()));

    if (auto checked = checkOpenCursor(cursorType); checked.hasException())
        return checked.releaseException();

    auto keyRange = function();
    if (keyRange.hasException())
        return keyRange.releaseException();
    RefPtr range = keyRange.releaseReturnValue();
    return finishOpenCursor(direction, cursorType, range.get());
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::openCursor(RefPtr<IDBKeyRange>&& range, IDBCursorDirection direction)
{
    return doOpenCursor(direction, IndexedDB::CursorType::KeyAndValue, [range = WTF::move(range)] {
        return range;
    });
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::openCursor(JSGlobalObject& execState, JSValue key, IDBCursorDirection direction)
{
    return doOpenCursor(direction, IndexedDB::CursorType::KeyAndValue, [state = &execState, key] {
        auto onlyResult = IDBKeyRange::only(*state, key);
        if (onlyResult.hasException())
            return ExceptionOr<RefPtr<IDBKeyRange>> { Exception(ExceptionCode::DataError, "Failed to execute 'openCursor' on 'IDBIndex': The parameter is not a valid key."_s) };

        return ExceptionOr<RefPtr<IDBKeyRange>> { onlyResult.releaseReturnValue() };
    });
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::openKeyCursor(RefPtr<IDBKeyRange>&& range, IDBCursorDirection direction)
{
    return doOpenCursor(direction, IndexedDB::CursorType::KeyOnly, [range = WTF::move(range)] {
        return range;
    });
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::openKeyCursor(JSGlobalObject& execState, JSValue key, IDBCursorDirection direction)
{
    return doOpenCursor(direction, IndexedDB::CursorType::KeyOnly, [state = &execState, key] {
        auto onlyResult = IDBKeyRange::only(*state, key);
        if (onlyResult.hasException())
            return ExceptionOr<RefPtr<IDBKeyRange>> { Exception(ExceptionCode::DataError, "Failed to execute 'openKeyCursor' on 'IDBIndex': The parameter is not a valid key."_s) };

        return ExceptionOr<RefPtr<IDBKeyRange>> { onlyResult.releaseReturnValue() };
    });
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::count(JSGlobalObject& execState, JSValue key)
{
    LOG(IndexedDB, "IDBIndex::count");

    auto idbKey = scriptValueToIDBKey(execState, key);
    RefPtr idbKeyPointer = idbKey->isValid() ? idbKey.ptr() : nullptr;

    return doCount(IDBKeyRangeData(idbKeyPointer.get()));
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::get(IDBKeyRange* range)
{
    LOG(IndexedDB, "IDBIndex::get");

    return doGet(IDBKeyRangeData(range));
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::get(JSGlobalObject& execState, JSValue key)
{
    LOG(IndexedDB, "IDBIndex::get");

    auto idbKey = scriptValueToIDBKey(execState, key);
    if (!idbKey->isValid())
        return doGet(Exception(ExceptionCode::DataError, "Failed to execute 'get' on 'IDBIndex': The parameter is not a valid key."_s));

    return doGet(IDBKeyRangeData(idbKey.ptr()));
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::doGet(ExceptionOr<IDBKeyRangeData> range)
{
    RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(protect(m_objectStore->transaction().database())->originThread()));

    if (m_deleted || m_objectStore->isDeleted())
        return Exception { ExceptionCode::InvalidStateError, "Failed to execute 'get' on 'IDBIndex': The index or its object store has been deleted."_s };

    Ref transaction = m_objectStore->transaction();
    if (!transaction->isActive())
        return Exception { ExceptionCode::TransactionInactiveError, "Failed to execute 'get' on 'IDBIndex': The transaction is inactive or finished."_s };

    if (range.hasException())
        return range.releaseException();
    auto keyRange = range.releaseReturnValue();

    if (keyRange.isNull())
        return Exception { ExceptionCode::DataError };

    return transaction->requestGetValue(*this, keyRange);
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::getKey(IDBKeyRange* range)
{
    LOG(IndexedDB, "IDBIndex::getKey");

    return doGetKey(IDBKeyRangeData(range));
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::getKey(JSGlobalObject& execState, JSValue key)
{
    LOG(IndexedDB, "IDBIndex::getKey");

    auto idbKey = scriptValueToIDBKey(execState, key);
    if (!idbKey->isValid())
        return doGetKey(Exception(ExceptionCode::DataError, "Failed to execute 'getKey' on 'IDBIndex': The parameter is not a valid key."_s));

    return doGetKey(IDBKeyRangeData(idbKey.ptr()));
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::doGetKey(ExceptionOr<IDBKeyRangeData> range)
{
    RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(protect(m_objectStore->transaction().database())->originThread()));

    if (m_deleted || m_objectStore->isDeleted())
        return Exception { ExceptionCode::InvalidStateError, "Failed to execute 'getKey' on 'IDBIndex': The index or its object store has been deleted."_s };

    Ref transaction = m_objectStore->transaction();
    if (!transaction->isActive())
        return Exception { ExceptionCode::TransactionInactiveError, "Failed to execute 'getKey' on 'IDBIndex': The transaction is inactive or finished."_s };

    if (range.hasException())
        return range.releaseException();
    auto keyRange = range.releaseReturnValue();
    
    if (keyRange.isNull())
        return Exception { ExceptionCode::DataError };

    return transaction->requestGetKey(*this, keyRange);
}

// https://w3c.github.io/IndexedDB/#create-a-request-to-retrieve-multiple-items
ExceptionOr<Ref<IDBRequest>> IDBIndex::doGetAllShared(IndexedDB::GetAllType getAllType, NOESCAPE const Function<ExceptionOr<ParsedGetAllQueryOrOptions>()>& function)
{
    String callingFunctionExceptionMessagePrefix;
    switch (getAllType) {
    case IndexedDB::GetAllType::Values:
        callingFunctionExceptionMessagePrefix = "Failed to execute 'getAll' on IDBIndex': "_s;
        break;
    case IndexedDB::GetAllType::Keys:
        callingFunctionExceptionMessagePrefix = "Failed to execute 'getAllKeys' on IDBIndex': "_s;
        break;
    case IndexedDB::GetAllType::Records:
        callingFunctionExceptionMessagePrefix = "Failed to execute 'getAllRecords' on IDBIndex': "_s;
        break;
    }

    Ref transaction = m_objectStore->transaction();
    RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(transaction->database().originThread()));

    if (m_deleted || m_objectStore->isDeleted())
        return Exception { ExceptionCode::InvalidStateError, makeString(callingFunctionExceptionMessagePrefix, "The index or its object store has been deleted."_s) };

    if (!transaction->isActive())
        return Exception { ExceptionCode::TransactionInactiveError, makeString(callingFunctionExceptionMessagePrefix, "The transaction is inactive or finished."_s) };

    auto exceptionOrParsedGetAllQueryOrOptions = function();
    if (exceptionOrParsedGetAllQueryOrOptions.hasException()) {
        auto exception = exceptionOrParsedGetAllQueryOrOptions.releaseException();
        return Exception { exception.code(), makeString(callingFunctionExceptionMessagePrefix, exception.releaseMessage()) };
    }

    auto parsedGetAllQueryOrOptions = exceptionOrParsedGetAllQueryOrOptions.releaseReturnValue();

    return transaction->requestGetAllIndexRecords(*this, parsedGetAllQueryOrOptions.keyRange.get(), getAllType, parsedGetAllQueryOrOptions.count, parsedGetAllQueryOrOptions.cursorDirection);
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::getAll(JSGlobalObject& execState, JSValue queryOrOptions, std::optional<uint32_t> count)
{
    LOG(IndexedDB, "IDBIndex::getAll");

    return doGetAllShared(IndexedDB::GetAllType::Values, [context = RefPtr { scriptExecutionContext() }, execState = &execState, queryOrOptions, count]() -> ExceptionOr<ParsedGetAllQueryOrOptions> {
        return parseQueryOrOptions(*execState, context, queryOrOptions, count);
    });
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::getAllKeys(JSGlobalObject& execState, JSValue queryOrOptions, std::optional<uint32_t> count)
{
    LOG(IndexedDB, "IDBIndex::getAllKeys");

    return doGetAllShared(IndexedDB::GetAllType::Keys, [context = RefPtr { scriptExecutionContext() }, execState = &execState, queryOrOptions, count]() -> ExceptionOr<ParsedGetAllQueryOrOptions> {
        return parseQueryOrOptions(*execState, context, queryOrOptions, count);
    });
}

ExceptionOr<Ref<IDBRequest>> IDBIndex::getAllRecords(JSGlobalObject& execState, IDBGetAllOptions&& options)
{
    LOG(IndexedDB, "IDBIndex::getAllRecords");

    return doGetAllShared(IndexedDB::GetAllType::Records, [execState = &execState, options]() -> ExceptionOr<ParsedGetAllQueryOrOptions> {
        return parseGetAllOptions(*execState, options);
    });
}

void IDBIndex::ref() const
{
    m_objectStore->ref();
}

void IDBIndex::deref() const
{
    m_objectStore->deref();
}

WebCoreOpaqueRoot IDBIndex::opaqueRoot()
{
    return WebCoreOpaqueRoot { m_objectStore.ptr() };
}

WebCoreOpaqueRoot root(IDBIndex* index)
{
    return index ? index->opaqueRoot() : nullptr;
}

} // namespace WebCore
