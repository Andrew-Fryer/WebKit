/*
 * Copyright (C) 2015-2025 Apple Inc. All rights reserved.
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

#include <WebCore/IDBIndexIdentifier.h>
#include <WebCore/IDBObjectStoreIdentifier.h>
#include <WebCore/IDBRequest.h>
#include <WebCore/IDBRequestData.h>
#include <WebCore/IDBResourceIdentifier.h>
#include <WebCore/IDBResultData.h>
#include <WebCore/IDBTransaction.h>
#include <WebCore/ScriptExecutionContext.h>
#include <optional>
#include <wtf/Function.h>
#include <wtf/MainThread.h>
#include <wtf/Markable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/Threading.h>

IGNORE_CLANG_WARNINGS_BEGIN("nullability-completeness")

namespace WebCore {

class IDBResultData;

namespace IndexedDB {
enum class IndexRecordType : bool;
}

namespace IDBClient {

class TransactionOperation : public ThreadSafeRefCounted<TransactionOperation> {
    WTF_MAKE_TZONE_ALLOCATED(TransactionOperation);
    friend class WebCore::IDBRequestData;
public:
    virtual ~TransactionOperation()
    {
        RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(originThread()));
    }

    SWIFT_UNSAFE void perform()
    {
        RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(originThread()));
        ASSERT(m_performFunction);
        m_performFunction();
        m_performFunction = { };
    }

    SWIFT_UNSAFE void transitionToCompleteOnThisThread(const IDBResultData& data)
    {
        RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(originThread()));
        m_transaction->operationCompletedOnServer(data, *this);
    }

    SWIFT_UNSAFE void transitionToComplete(const IDBResultData&, RefPtr<TransactionOperation>&&);

    SWIFT_UNSAFE void doComplete(const IDBResultData& data)
    {
        RELEASE_ASSERT(canCurrentThreadAccessThreadLocalData(originThread()));

        if (m_performFunction)
            m_performFunction = { };

        // Due to race conditions between the server sending an "operation complete" message and the client
        // forcefully aborting an operation, it's unavoidable that this method might be called twice.
        // It's okay to handle that gracefully with an early return.
        if (m_didComplete)
            return;
        m_didComplete = true;

        if (m_completeFunction) {
            m_completeFunction(data);
            // m_completeFunction should not hold ref to this TransactionOperation after its execution.
            m_completeFunction = { };
        }
        m_transaction->operationCompletedOnClient(*this);
    }

    const IDBResourceIdentifier& identifier() const LIFETIME_BOUND { return m_identifier; }

    Thread& originThread() const LIFETIME_BOUND { return m_originThread.get(); }

    IDBRequest* idbRequest() LIFETIME_BOUND { return m_idbRequest.get(); }
    IDBTransaction& transaction() const LIFETIME_BOUND { return m_transaction.get(); }

    bool nextRequestCanGoToServer() const { return m_nextRequestCanGoToServer && m_idbRequest; }
    void setNextRequestCanGoToServer(bool nextRequestCanGoToServer) { m_nextRequestCanGoToServer = nextRequestCanGoToServer; }

    uint64_t operationID() const { return m_operationID; }
    std::optional<ScriptExecutionContextIdentifier> scriptExecutionContextIdentifier() const { return m_scriptExecutionContextIdentifier; }

protected:
    TransactionOperation(IDBTransaction&);
    TransactionOperation(IDBTransaction&, IDBRequest&);

    const Ref<IDBTransaction> m_transaction;
    IDBResourceIdentifier m_identifier;
    Markable<IDBObjectStoreIdentifier> m_objectStoreIdentifier;
    Markable<IDBIndexIdentifier> m_indexIdentifier;
    std::optional<IDBResourceIdentifier> m_cursorIdentifier;
    IndexedDB::IndexRecordType m_indexRecordType { IndexedDB::IndexRecordType::Key };
    Function<void()> m_performFunction;
    Function<void(const IDBResultData&)> m_completeFunction;

private:
    IDBResourceIdentifier transactionIdentifier() const { return m_transaction->info().identifier(); }
    std::optional<IDBObjectStoreIdentifier> objectStoreIdentifier() const { return m_objectStoreIdentifier; }
    std::optional<IDBIndexIdentifier> indexIdentifier() const { return m_indexIdentifier; }
    std::optional<IDBResourceIdentifier> cursorIdentifier() const { return m_cursorIdentifier; }
    IndexedDB::IndexRecordType indexRecordType() const { return m_indexRecordType; }

    const Ref<Thread> m_originThread { Thread::currentSingleton() };
    const RefPtr<IDBRequest> m_idbRequest;
    bool m_nextRequestCanGoToServer { true };
    bool m_didComplete { false };

    uint64_t m_operationID { 0 };
    std::optional<ScriptExecutionContextIdentifier> m_scriptExecutionContextIdentifier;
};

class TransactionOperationImpl final : public TransactionOperation {
    WTF_MAKE_TZONE_ALLOCATED(TransactionOperationImpl);
public:
    template<typename... Args> static Ref<TransactionOperationImpl> create(Args&&... args) { return adoptRef(*new TransactionOperationImpl(std::forward<Args>(args)...)); }
private:
    TransactionOperationImpl(IDBTransaction& transaction, Function<void(const IDBResultData&)> completeMethod, Function<void(TransactionOperation&)> performMethod)
        : TransactionOperation(transaction)
    {
        ASSERT(performMethod);
        m_performFunction = [protectedThis = Ref { *this }, performMethod = WTF::move(performMethod)] {
            performMethod(protectedThis.get());
        };

        if (completeMethod) {
            m_completeFunction = [protectedThis = Ref { *this }, completeMethod = WTF::move(completeMethod)] (const IDBResultData& resultData) {
                completeMethod(resultData);
            };
        }
    }

    TransactionOperationImpl(IDBTransaction& transaction, IDBRequest& request, Function<void(const IDBResultData&)> completeMethod, Function<void(TransactionOperation&)> performMethod)
        : TransactionOperation(transaction, request)
    {
        ASSERT(performMethod);
        m_performFunction = [protectedThis = Ref { *this }, performMethod = WTF::move(performMethod)] {
            performMethod(protectedThis.get());
        };

        if (completeMethod) {
            m_completeFunction = [protectedThis = Ref { *this }, completeMethod = WTF::move(completeMethod)] (const IDBResultData& resultData) {
                completeMethod(resultData);
            };
        }
    }
};

// Builds a TransactionOperation whose perform and complete closures Swift keeps in a table under token; the operation
// drops the token's entry once, when it has dropped both of its functions. hasComplete false gives an operation with no completion.
using TransactionOperationRef = Ref<TransactionOperation>;

class TransactionOperationToken {
    WTF_MAKE_NONCOPYABLE(TransactionOperationToken);
public:
    explicit TransactionOperationToken(uint64_t token)
        : m_token(token)
    {
    }
    ~TransactionOperationToken() { IDBTransaction::destroyOperation(m_token); }
    uint64_t token() const { return m_token; }
private:
    uint64_t m_token;
};

inline TransactionOperationRef createTransactionOperation(IDBTransaction& transaction, IDBRequest* request, bool hasComplete, uint64_t token)
{
    auto owner = std::make_shared<TransactionOperationToken>(token);
    Function<void(TransactionOperation&)> performFunction = [owner](TransactionOperation& operation) {
        // The call can complete the running operation (connectionClosedFromServer), which drops both lambdas.
        auto protectedOwner = owner;
        IDBTransaction::performOperation(protectedOwner->token(), operation);
    };
    Function<void(const IDBResultData&)> completeFunction;
    if (hasComplete) {
        completeFunction = [owner = WTF::move(owner)](const IDBResultData& result) {
            IDBTransaction::completeOperation(owner->token(), IDBResultData { result });
        };
    }
    if (request)
        return TransactionOperationImpl::create(transaction, *request, WTF::move(completeFunction), WTF::move(performFunction));
    return TransactionOperationImpl::create(transaction, WTF::move(completeFunction), WTF::move(performFunction));
}

} // namespace IDBClient
} // namespace WebCore

IGNORE_CLANG_WARNINGS_END
