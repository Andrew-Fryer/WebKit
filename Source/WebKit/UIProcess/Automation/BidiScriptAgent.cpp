/*
 * Copyright (C) 2025 Apple Inc. All rights reserved.
 * Copyright (C) 2025 Microsoft Corporation. All rights reserved.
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
#include "BidiScriptAgent.h"

#if ENABLE(WEBDRIVER_BIDI)

#include "AutomationProtocolObjects.h"
#include "BidiEventNames.h"
#include "FrameTreeNodeData.h"
#include "WebAutomationSession.h"
#include "WebAutomationSessionMacros.h"
#include "WebDriverBidiProcessor.h"
#include "WebDriverBidiProtocolObjects.h"
#include "WebFrameProxy.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include "WebProcessPool.h"
#include <wtf/Borrow.h>
#include <wtf/Box.h>
#include <wtf/CallbackAggregator.h>
#include <wtf/HexNumber.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

using namespace Inspector;
using BrowsingContext = Inspector::Protocol::BidiBrowsingContext::BrowsingContext;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiScriptAgent);

BidiScriptAgent::BidiScriptAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
    , m_scriptDomainDispatcher(BidiScriptBackendDispatcher::create(backendDispatcher, this))
    , m_swiftState(makeUniqueWithoutFastMallocCheck<BidiScriptAgentSwiftState>(BidiScriptAgentSwiftState::init()))
{
}

BidiScriptAgent::~BidiScriptAgent() = default;

static Ref<Inspector::Protocol::BidiScript::RemoteValue> makeProtocolRemoteValue(const JSON::Object& object)
{
    using RemoteValue = Inspector::Protocol::BidiScript::RemoteValue;
    using RemoteValueType = Inspector::Protocol::BidiScript::RemoteValueType;

    auto parsedType = Inspector::Protocol::WebDriverBidiHelpers::parseEnumValueFromString<RemoteValueType>(object.getString("type"_s));
    auto remoteValue = RemoteValue::create().setType(parsedType.value_or(RemoteValueType::Undefined)).release();
    if (auto value = object.getValue("value"_s))
        remoteValue->setValue(value.releaseNonNull());
    if (auto sharedId = object.getString("sharedId"_s); !sharedId.isNull())
        remoteValue->setSharedId(sharedId);
    if (auto handle = object.getString("handle"_s); !handle.isNull())
        remoteValue->setHandle(handle);
    if (auto internalId = object.getString("internalId"_s); !internalId.isNull())
        remoteValue->setInternalId(internalId);
    return remoteValue;
}

static Ref<Inspector::Protocol::BidiScript::RealmInfo> makeProtocolRealmInfo(const BidiScriptAgentSupport::RealmInfoFields& fields)
{
    auto realmInfo = Inspector::Protocol::BidiScript::RealmInfo::create().setRealm(fields.realm).setOrigin(fields.origin).setType(fields.type).release();
    if (!fields.context.isNull())
        realmInfo->setContext(fields.context);
    if (!fields.owners.isEmpty()) {
        auto owners = JSON::ArrayOf<String>::create();
        for (const auto& owner : fields.owners)
            owners->addItem(owner);
        realmInfo->setOwners(WTF::move(owners));
    }
    return realmInfo;
}

static RealmIdentifier realmIdentifierFromPair(uint64_t processID, uint64_t objectID)
{
    return RealmIdentifier { NonProcessQualifiedRealmIdentifier { objectID }, WebCore::ProcessIdentifier { processID } };
}

namespace BidiScriptAgentSupport {

void setJSONValue(JSON::Object& object, const String& key, JSON::Value& value)
{
    object.setValue(key, Ref { value });
}

void pushJSONValue(JSON::Array& array, JSON::Value& value)
{
    array.pushValue(Ref { value });
}

bool extractBrowsingContextHandles(WebAutomationSession& session, const String& browsingContext, String& outTopLevelHandle, String& outFrameHandle, String& outError)
{
    auto handles = session.extractBrowsingContextHandles(browsingContext);
    if (!handles) {
        outError = handles.error().toProtocolString();
        return false;
    }
    outTopLevelHandle = handles->first;
    outFrameHandle = handles->second;
    return true;
}

String resolveWindowContextHandle(WebAutomationSession& session, uint64_t rawFrameID)
{
    RefPtr frame = WebCore::FrameIdentifier::isValidIdentifier(rawFrameID) ? WebFrameProxy::webFrame(WebCore::FrameIdentifier(rawFrameID)) : nullptr;
    RefPtr page = frame ? frame->page() : nullptr;
    return (page && page->activeAutomationSession().get() == &session) ? session.effectiveHandleForWebFrameProxy(*frame) : String();
}

bool hasPageForHandle(WebAutomationSession& session, const String& handle)
{
    return !!session.webPageProxyForHandle(handle);
}

String userContextIDForPageHandle(WebAutomationSession& session, const String& handle)
{
    RefPtr page = session.webPageProxyForHandle(handle);
    if (!page)
        return { };
    return page->sessionID() == PAL::SessionID::defaultSessionID() ? "default"_s : makeString(hex(page->sessionID().toUInt64(), 16));
}

void evaluatePreloadScript(WebAutomationSession& session, const String& browsingContext, const String& frameHandle, const String& functionDeclaration, JSON::Array& arguments)
{
    session.evaluateJavaScriptFunctionForBidi(browsingContext, frameHandle, functionDeclaration, Ref { arguments }, false, [](auto) { });
}

void emitRealmCreatedEvent(WebAutomationSession& session, const String& realmID, const String& origin, Inspector::Protocol::BidiScript::RealmType type, const String& context, const StringVector& owners, const StringVector& associatedTopLevelContexts)
{
    HashSet<BrowsingContext> topLevelSet;
    for (const auto& id : associatedTopLevelContexts)
        topLevelSet.add(id);
    session.bidiProcessor().emitEventIfEnabled(BidiEventNames::Script::RealmCreated, topLevelSet, [&] {
        RefPtr<JSON::ArrayOf<String>> ownerRealms;
        if (!owners.isEmpty()) {
            ownerRealms = JSON::ArrayOf<String>::create();
            for (const auto& ownerRealm : owners)
                ownerRealms->addItem(ownerRealm);
        }
        session.bidiProcessor().scriptDomainNotifier().realmCreated(realmID, origin, type, context, WTF::move(ownerRealms));
    });
}

void emitRealmDestroyedEvent(WebAutomationSession& session, const String& realmID, const StringVector& associatedTopLevelContexts)
{
    HashSet<BrowsingContext> topLevelSet;
    for (const auto& id : associatedTopLevelContexts)
        topLevelSet.add(id);
    session.bidiProcessor().emitEventIfEnabled(BidiEventNames::Script::RealmDestroyed, topLevelSet, [&] {
        session.bidiProcessor().scriptDomainNotifier().realmDestroyed(realmID);
    });
}

} // namespace BidiScriptAgentSupport

void BidiScriptAgent::removeActiveRealmsFromMirror(const BidiScriptAgentSupport::UInt64Vector& removedRealmPairs)
{
    for (size_t i = 0; i + 1 < removedRealmPairs.size(); i += 2)
        m_activeRealms.remove(realmIdentifierFromPair(removedRealmPairs[i], removedRealmPairs[i + 1]));
}

void BidiScriptAgent::callFunction(const String& functionDeclaration, bool awaitPromise, Ref<JSON::Object>&& target, RefPtr<JSON::Array>&& arguments, std::optional<Inspector::Protocol::BidiScript::ResultOwnership>&&, RefPtr<JSON::Object>&& optionalSerializationOptions, RefPtr<JSON::Object>&& optionalThis, std::optional<bool>&& optionalUserActivation, CommandCallbackOf<Inspector::Protocol::BidiScript::EvaluateResultType, String, RefPtr<Inspector::Protocol::BidiScript::RemoteValue>, RefPtr<Inspector::Protocol::BidiScript::ExceptionDetails>>&& callback)
{
    RefPtr session = m_session.get();
    auto argumentsArray = JSON::Array::create();
    BidiScriptAgentSupport::PreparedScriptTarget prepared;
    m_swiftState->prepareCallFunction(target.ptr(), arguments.get(), optionalSerializationOptions.get(), optionalThis.get(), session.get(), argumentsArray.ptr(), prepared);
    if (!prepared.error.isEmpty()) {
        callback(makeUnexpected(WTF::move(prepared.error)));
        return;
    }

    auto targetRealmIdentifier = prepared.hasTargetRealm ? std::optional<RealmIdentifier>(realmIdentifierFromPair(prepared.targetRealmProcessID, prepared.targetRealmObjectID)) : std::nullopt;
    session->evaluateBidiCallFunction(prepared.topLevelContextHandle, prepared.frameHandle, targetRealmIdentifier, functionDeclaration, WTF::move(argumentsArray), WTF::move(optionalThis), awaitPromise, prepared.maxObjectDepth, prepared.maxDomDepth, prepared.includeShadowTree, optionalUserActivation.value_or(false), std::nullopt,
        [weakThis = WeakPtr { *this }, callback = WTF::move(callback)](Inspector::CommandResultOf<String, RealmIdentifier>&& result) mutable {
            CheckedPtr protectedThis = weakThis;
            if (!protectedThis || !result) {
                callback(makeUnexpected(protectedThis ? result.error() : STRING_FOR_PREDEFINED_ERROR_NAME(InternalError)));
                return;
            }
            auto [serializedResult, executionRealmIdentifier] = WTF::move(result.value());
            auto realmID = protectedThis->m_swiftState->formatRealmIdentifier(executionRealmIdentifier.processIdentifier().toUInt64(), executionRealmIdentifier.object().toUInt64());
            protectedThis->finishEvaluateBidiScriptResult(realmID, WTF::move(serializedResult), WTF::move(callback));
        });
}

void BidiScriptAgent::disown(Ref<JSON::Array>&& handles, Ref<JSON::Object>&& target, CommandCallback<void>&& callback)
{
    RefPtr session = m_session.get();
    auto error = m_swiftState->disown(handles.ptr(), target.ptr(), session.get());
    callback(error.isEmpty() ? CommandResult<void> { } : makeUnexpected(WTF::move(error)));
}

void BidiScriptAgent::evaluate(const String& expression, bool awaitPromise, Ref<JSON::Object>&& target, std::optional<Inspector::Protocol::BidiScript::ResultOwnership>&&, RefPtr<JSON::Object>&& optionalSerializationOptions, std::optional<bool>&&, CommandCallbackOf<Inspector::Protocol::BidiScript::EvaluateResultType, String, RefPtr<Inspector::Protocol::BidiScript::RemoteValue>, RefPtr<Inspector::Protocol::BidiScript::ExceptionDetails>>&& callback)
{
    RefPtr session = m_session.get();
    BidiScriptAgentSupport::PreparedScriptTarget prepared;
    m_swiftState->prepareEvaluate(target.ptr(), optionalSerializationOptions.get(), session.get(), prepared);
    if (!prepared.error.isEmpty()) {
        callback(makeUnexpected(WTF::move(prepared.error)));
        return;
    }

    session->evaluateBidiScript(prepared.topLevelContextHandle, prepared.frameHandle, expression, awaitPromise, prepared.maxObjectDepth, prepared.maxDomDepth, prepared.includeShadowTree, std::nullopt,
        [weakThis = WeakPtr { *this }, callback = WTF::move(callback), browsingContext = prepared.browsingContext.isolatedCopy()](Inspector::CommandResult<String>&& result) mutable {
            CheckedPtr protectedThis = weakThis.get();
            if (!protectedThis) {
                callback(makeUnexpected(STRING_FOR_PREDEFINED_ERROR_NAME(InternalError)));
                return;
            }
            String realmID = protectedThis->m_swiftState->generateRealmIDForBrowsingContext(browsingContext);
            protectedThis->finishEvaluateBidiScriptResult(realmID, WTF::move(result), WTF::move(callback));
        });
}

void BidiScriptAgent::finishEvaluateBidiScriptResult(const String& realmID, Inspector::CommandResult<String>&& result, Inspector::CommandCallbackOf<Inspector::Protocol::BidiScript::EvaluateResultType, String, RefPtr<Inspector::Protocol::BidiScript::RemoteValue>, RefPtr<Inspector::Protocol::BidiScript::ExceptionDetails>>&& callback)
{
    RefPtr session = m_session;
    if (!session || !result) {
        callback(makeUnexpected((session && !result.error().isEmpty()) ? result.error() : STRING_FOR_PREDEFINED_ERROR_NAME(InternalError)));
        return;
    }

    auto remoteValueObject = JSON::Object::create();
    auto stackFramesJSON = JSON::Array::create();
    BidiScriptAgentSupport::ParsedEvaluateResult parsed;
    m_swiftState->parseEvaluateResult(result.value(), session.get(), remoteValueObject.ptr(), stackFramesJSON.ptr(), parsed);
    if (!parsed.error.isEmpty()) {
        callback(makeUnexpected(WTF::move(parsed.error)));
        return;
    }

    auto remoteValue = makeProtocolRemoteValue(remoteValueObject);
    if (parsed.isException) {
        auto callFrames = JSON::ArrayOf<Inspector::Protocol::BidiScript::StackFrame>::create();
        for (size_t i = 0; i < stackFramesJSON->length(); ++i) {
            if (auto frameObj = stackFramesJSON->get(i)->asObject()) {
                callFrames->addItem(Inspector::Protocol::BidiScript::StackFrame::create()
                    .setLineNumber(frameObj->getInteger("lineNumber"_s).value_or(0))
                    .setColumnNumber(frameObj->getInteger("columnNumber"_s).value_or(0))
                    .setFunctionName(frameObj->getString("functionName"_s))
                    .setUrl(frameObj->getString("url"_s))
                    .release());
            }
        }
        auto exceptionDetails = Inspector::Protocol::BidiScript::ExceptionDetails::create()
            .setLineNumber(parsed.lineNumber)
            .setColumnNumber(parsed.columnNumber)
            .setText(parsed.exceptionText)
            .setException(WTF::move(remoteValue))
            .setStackTrace(Inspector::Protocol::BidiScript::StackTrace::create().setCallFrames(WTF::move(callFrames)).release())
            .release();
        callback({ { Inspector::Protocol::BidiScript::EvaluateResultType::Exception, realmID, nullptr, WTF::move(exceptionDetails) } });
        return;
    }

    callback({ { Inspector::Protocol::BidiScript::EvaluateResultType::Success, realmID, WTF::move(remoteValue), nullptr } });
}

void BidiScriptAgent::getRealms(const BrowsingContext& optionalBrowsingContext, std::optional<Inspector::Protocol::BidiScript::RealmType>&& optionalRealmType, Inspector::CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::BidiScript::RealmInfo>>>&& callback)
{
    RefPtr session = m_session.get();
    String targetPageHandle;
    bool shortCircuitEmpty = false;
    auto error = m_swiftState->validateGetRealms(optionalBrowsingContext, optionalRealmType.has_value(), optionalRealmType.value_or(Inspector::Protocol::BidiScript::RealmType::Window), session.get(), targetPageHandle, shortCircuitEmpty);
    if (!error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }
    if (shortCircuitEmpty) {
        callback(JSON::ArrayOf<Inspector::Protocol::BidiScript::RealmInfo>::create());
        return;
    }

    Deque<Ref<WebPageProxy>> pagesToProcess;
    if (!targetPageHandle.isEmpty()) {
        RefPtr page = session->webPageProxyForHandle(targetPageHandle);
        if (!page) {
            callback(makeUnexpected(STRING_FOR_PREDEFINED_ERROR_NAME(FrameNotFound)));
            return;
        }
        pagesToProcess.append(*page);
    } else {
        RefPtr processPool = session->processPool();
        for (Ref process : borrow(processPool->processes())) {
            for (Ref page : process->mainPages()) {
                if (page->isControlledByAutomation())
                    pagesToProcess.append(page);
            }
        }
    }

    if (pagesToProcess.isEmpty()) {
        callback(JSON::ArrayOf<Inspector::Protocol::BidiScript::RealmInfo>::create());
        return;
    }

    std::optional<String> contextHandleFilter = optionalBrowsingContext.isEmpty() ? std::nullopt : std::optional<String>(optionalBrowsingContext);
    processRealmsForPagesAsync(WTF::move(pagesToProcess), WTF::move(optionalRealmType), WTF::move(contextHandleFilter), { }, WTF::move(callback));
}

static void flattenExecutionReadyFrames(FrameTreeNodeData&& node, WebAutomationSession& session, const std::optional<String>& contextHandleFilter, Vector<std::pair<WebCore::FrameIdentifier, String>>& outFrames)
{
    if (node.info.documentID) {
        if (RefPtr frame = WebFrameProxy::webFrame(node.info.frameID)) {
            if (RefPtr page = frame->page(); page && page->isControlledByAutomation()) {
                auto handle = session.effectiveHandleForWebFrameProxy(*frame);
                if (!contextHandleFilter || handle == *contextHandleFilter)
                    outFrames.append({ node.info.frameID, WTF::move(handle) });
            }
        }
    }
    for (auto& child : borrow(node.children))
        flattenExecutionReadyFrames(WTF::move(child), session, contextHandleFilter, outFrames);
}

void BidiScriptAgent::processRealmsForPagesAsync(Deque<Ref<WebPageProxy>>&& pagesToProcess, std::optional<Inspector::Protocol::BidiScript::RealmType>&& optionalRealmType, std::optional<String>&& contextHandleFilter, Vector<RefPtr<Inspector::Protocol::BidiScript::RealmInfo>>&& accumulated, Inspector::CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::BidiScript::RealmInfo>>>&& callback)
{
    if (pagesToProcess.isEmpty()) {
        auto realmsArray = JSON::ArrayOf<Inspector::Protocol::BidiScript::RealmInfo>::create();
        for (auto& realmInfo : borrow(accumulated)) {
            if (realmInfo && (!optionalRealmType || *optionalRealmType == Inspector::Protocol::BidiScript::RealmType::Window))
                realmsArray->addItem(realmInfo.releaseNonNull());
        }
        callback(WTF::move(realmsArray));
        return;
    }

    Ref<WebPageProxy> currentPage = pagesToProcess.first();
    pagesToProcess.removeFirst();

    currentPage->getAllFrames([weakThis = WeakPtr { *this }, pagesToProcess = WTF::move(pagesToProcess), optionalRealmType = WTF::move(optionalRealmType), contextHandleFilter = WTF::move(contextHandleFilter), accumulated = WTF::move(accumulated), callback = WTF::move(callback)](std::optional<FrameTreeNodeData>&& frameTree) mutable {
        CheckedPtr protectedThis = weakThis;
        RefPtr session = protectedThis ? protectedThis->m_session.get() : nullptr;
        if (!protectedThis || !session) {
            callback(makeUnexpected(STRING_FOR_PREDEFINED_ERROR_NAME(InternalError)));
            return;
        }

        Vector<std::pair<WebCore::FrameIdentifier, String>> candidateFrames;
        if (frameTree)
            flattenExecutionReadyFrames(WTF::move(*frameTree), *session, contextHandleFilter, candidateFrames);

        auto candidateRealms = Box<Vector<RefPtr<Inspector::Protocol::BidiScript::RealmInfo>>>::create();
        candidateRealms->grow(candidateFrames.size());
        Ref aggregator = CallbackAggregator::create([weakThis, pagesToProcess = WTF::move(pagesToProcess), optionalRealmType = WTF::move(optionalRealmType), contextHandleFilter = WTF::move(contextHandleFilter), accumulated = WTF::move(accumulated), callback = WTF::move(callback), candidateRealms] mutable {
            CheckedPtr protectedThis = weakThis;
            if (!protectedThis) {
                callback(makeUnexpected(STRING_FOR_PREDEFINED_ERROR_NAME(InternalError)));
                return;
            }
            for (auto& realmInfo : *candidateRealms)
                accumulated.append(WTF::move(realmInfo));
            protectedThis->processRealmsForPagesAsync(WTF::move(pagesToProcess), WTF::move(optionalRealmType), WTF::move(contextHandleFilter), WTF::move(accumulated), WTF::move(callback));
        });

        for (size_t index = 0; index < candidateFrames.size(); ++index) {
            auto& [frameID, contextHandle] = candidateFrames[index];
            auto pageAndFrameHandles = session->extractBrowsingContextHandles(contextHandle);
            if (!pageAndFrameHandles)
                continue;
            session->getBidiRealmInfo(pageAndFrameHandles->first, pageAndFrameHandles->second, [weakThis, aggregator, candidateRealms, index, frameID](std::optional<RealmIdentifier>&& realmIdentifier) mutable {
                CheckedPtr protectedThis = weakThis;
                if (!protectedThis || !realmIdentifier)
                    return;
                BidiScriptAgentSupport::RealmInfoFields fields;
                if (protectedThis->m_swiftState->windowRealmInfoFields(realmIdentifier->processIdentifier().toUInt64(), realmIdentifier->object().toUInt64(), frameID.toUInt64(), fields))
                    (*candidateRealms)[index] = makeProtocolRealmInfo(fields);
            });
        }
    });
}

void BidiScriptAgent::addPreloadScript(const String& functionDeclaration, RefPtr<JSON::Array>&& optionalArguments, RefPtr<JSON::Array>&& optionalContexts, const String& optionalSandbox, RefPtr<JSON::Array>&& optionalUserContexts, Inspector::CommandCallback<String>&& callback)
{
    RefPtr session = m_session;
    String scriptHandle;
    auto error = m_swiftState->addPreloadScript(functionDeclaration, optionalArguments.get(), optionalContexts.get(), optionalSandbox, optionalUserContexts.get(), session.get(), PreloadScriptIdentifier::generate().toUInt64(), scriptHandle);
    callback(error.isEmpty() ? CommandResult<String> { WTF::move(scriptHandle) } : makeUnexpected(WTF::move(error)));
}

void BidiScriptAgent::removePreloadScript(const String& script, Inspector::CommandCallback<void>&& callback)
{
    auto error = m_swiftState->removePreloadScript(script);
    callback(error.isEmpty() ? CommandResult<void> { } : makeUnexpected(WTF::move(error)));
}

void BidiScriptAgent::executePreloadScriptsForContext(const String& browsingContext, const String& frameHandle)
{
    RefPtr session = m_session;
    m_swiftState->executePreloadScriptsForContext(browsingContext, frameHandle, session.get());
}

void BidiScriptAgent::notifyRealmCreatedFromBrowsingContext(RealmIdentifier realmIdentifier, WebCore::FrameIdentifier frameIdentifier, BrowsingContext browsingContext, BrowsingContext topLevelContext, const WebCore::SecurityOriginData& origin)
{
    RefPtr session = m_session;
    removeActiveRealmsFromMirror(m_swiftState->notifyRealmCreatedFromBrowsingContext(realmIdentifier.processIdentifier().toUInt64(), realmIdentifier.object().toUInt64(), frameIdentifier.toUInt64(), browsingContext, topLevelContext, origin.isOpaque(), origin.isOpaque() ? String() : origin.toString(), session.get()));
    m_activeRealms.set(realmIdentifier, RealmInfo { origin.isolatedCopy(), Inspector::Protocol::BidiScript::RealmType::Window, browsingContext, { }, { }, true, frameIdentifier });
}

void BidiScriptAgent::notifyRealmDestroyedFromBrowsingContext(RealmIdentifier realmIdentifier, BrowsingContext browsingContext)
{
    RefPtr session = m_session;
    removeActiveRealmsFromMirror(m_swiftState->notifyRealmDestroyedFromBrowsingContext(realmIdentifier.processIdentifier().toUInt64(), realmIdentifier.object().toUInt64(), browsingContext, session.get()));
}

void BidiScriptAgent::notifyRealmsDestroyedForProcess(WebCore::ProcessIdentifier processIdentifier)
{
    RefPtr session = m_session;
    removeActiveRealmsFromMirror(m_swiftState->notifyRealmsDestroyedForProcess(processIdentifier.toUInt64(), session.get()));
}

void BidiScriptAgent::notifyRealmCreatedFromWorker(const WorkerIdentifier& workerIdentifier, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier realmIdentifier, RealmIdentifier ownerRealmIdentifier, BrowsingContext ownerBrowsingContext, const WebCore::SecurityOriginData& origin)
{
    RefPtr session = m_session;
    if (m_swiftState->notifyRealmCreatedFromWorker(workerIdentifier, ownerFrameIdentifier.toUInt64(), realmIdentifier.processIdentifier().toUInt64(), realmIdentifier.object().toUInt64(), ownerRealmIdentifier.processIdentifier().toUInt64(), ownerRealmIdentifier.object().toUInt64(), ownerBrowsingContext, origin.isOpaque(), origin.isOpaque() ? String() : origin.toString(), session.get()))
        m_activeRealms.set(realmIdentifier, RealmInfo { origin.isolatedCopy(), Inspector::Protocol::BidiScript::RealmType::DedicatedWorker, std::nullopt, { ownerRealmIdentifier }, { }, true, std::nullopt });
}

void BidiScriptAgent::notifyRealmDestroyedFromWorker(const WorkerIdentifier& workerIdentifier, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier realmIdentifier, RealmIdentifier ownerRealmIdentifier)
{
    RefPtr session = m_session;
    removeActiveRealmsFromMirror(m_swiftState->notifyRealmDestroyedFromWorker(workerIdentifier, ownerFrameIdentifier.toUInt64(), realmIdentifier.processIdentifier().toUInt64(), realmIdentifier.object().toUInt64(), ownerRealmIdentifier.processIdentifier().toUInt64(), ownerRealmIdentifier.object().toUInt64(), session.get()));
}

void BidiScriptAgent::removeDedicatedWorkerRealmsForBrowsingContext(const BrowsingContext& browsingContext)
{
    RefPtr session = m_session;
    removeActiveRealmsFromMirror(m_swiftState->removeDedicatedWorkerRealmsForBrowsingContext(browsingContext, session.get()));
}

std::optional<bool> BidiScriptAgent::dedicatedWorkerRealmMatches(RealmIdentifier realmIdentifier, const WorkerIdentifier& workerIdentifier, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier ownerRealmIdentifier) const
{
    int8_t result = m_swiftState->dedicatedWorkerRealmMatches(realmIdentifier.processIdentifier().toUInt64(), realmIdentifier.object().toUInt64(), workerIdentifier, ownerFrameIdentifier.toUInt64(), ownerRealmIdentifier.processIdentifier().toUInt64(), ownerRealmIdentifier.object().toUInt64());
    return result < 0 ? std::nullopt : std::optional<bool>(static_cast<bool>(result));
}

std::optional<RealmIdentifier> BidiScriptAgent::realmIdentifierForBrowsingContext(const String& browsingContext) const
{
    uint64_t processID = 0;
    uint64_t objectID = 0;
    return m_swiftState->realmIdentifierForBrowsingContext(browsingContext, processID, objectID) ? std::optional<RealmIdentifier>(realmIdentifierFromPair(processID, objectID)) : std::nullopt;
}

void BidiScriptAgent::emitEventsForActiveRealms(const HashSet<String>& contextFilter)
{
    RefPtr session = m_session;
    m_swiftState->emitEventsForActiveRealms(copyToVector(contextFilter), session.get());
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
