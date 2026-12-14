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

#pragma once

#if ENABLE(WEBDRIVER_BIDI)

#include "IdentifierTypes.h"
#include "WebDriverBidiBackendDispatchers.h"
#include "WebPageProxyIdentifier.h"
#include <JavaScriptCore/InspectorBackendDispatcher.h>
#include <WebCore/FrameIdentifier.h>
#include <WebCore/SecurityOriginData.h>
#include <memory>
#include <optional>
#include <wtf/CanMakeWeakPtr.h>
#include <wtf/CheckedRef.h>
#include <wtf/Deque.h>
#include <wtf/Forward.h>
#include <wtf/HashMap.h>
#include <wtf/HashSet.h>
#include <wtf/Noncopyable.h>
#include <wtf/ObjectIdentifier.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/WeakPtr.h>
#include <wtf/text/WTFString.h>

namespace WebKit {

enum PreloadScriptIdentifierType { };
using PreloadScriptIdentifier = ObjectIdentifier<PreloadScriptIdentifierType>;
using WorkerIdentifier = String;

class BidiScriptAgentSwiftState;
class WebAutomationSession;
class WebFrameProxy;
class WebPageProxy;
struct FrameTreeNodeData;
struct FrameInfoData;

namespace BidiScriptAgentSupport {

using StringVector = Vector<String>;
using UInt64Vector = Vector<uint64_t>;

struct PreparedScriptTarget {
    String topLevelContextHandle;
    String frameHandle;
    String browsingContext;
    bool hasTargetRealm { false };
    uint64_t targetRealmProcessID { 0 };
    uint64_t targetRealmObjectID { 0 };
    std::optional<double> maxObjectDepth;
    std::optional<double> maxDomDepth;
    String includeShadowTree;
    String error;
};

struct ParsedEvaluateResult {
    String error;
    bool isException { false };
    String exceptionText;
    unsigned lineNumber { 0 };
    unsigned columnNumber { 0 };
};

struct RealmInfoFields {
    String realm;
    String origin;
    Inspector::Protocol::BidiScript::RealmType type { Inspector::Protocol::BidiScript::RealmType::Window };
    String context;
    StringVector owners;
};

void setJSONValue(JSON::Object&, const String& key, JSON::Value&);
void pushJSONValue(JSON::Array&, JSON::Value&);
bool extractBrowsingContextHandles(WebAutomationSession&, const String& browsingContext, String& outTopLevelHandle, String& outFrameHandle, String& outError);
String resolveWindowContextHandle(WebAutomationSession&, uint64_t rawFrameID);
bool hasPageForHandle(WebAutomationSession&, const String& handle);
String userContextIDForPageHandle(WebAutomationSession&, const String& handle);
void evaluatePreloadScript(WebAutomationSession&, const String& browsingContext, const String& frameHandle, const String& functionDeclaration, JSON::Array& arguments);
void emitRealmCreatedEvent(WebAutomationSession&, const String& realmID, const String& origin, Inspector::Protocol::BidiScript::RealmType, const String& context, const StringVector& owners, const StringVector& associatedTopLevelContexts);
void emitRealmDestroyedEvent(WebAutomationSession&, const String& realmID, const StringVector& associatedTopLevelContexts);

} // namespace BidiScriptAgentSupport

class BidiScriptAgent final : public Inspector::BidiScriptBackendDispatcherHandler, public CanMakeWeakPtr<BidiScriptAgent>, public CanMakeCheckedPtr<BidiScriptAgent> {
    WTF_MAKE_TZONE_ALLOCATED(BidiScriptAgent);
    WTF_MAKE_NONCOPYABLE(BidiScriptAgent);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(BidiScriptAgent);

public:
    struct RealmInfo {
        WebCore::SecurityOriginData origin;
        Inspector::Protocol::BidiScript::RealmType type;
        std::optional<Inspector::Protocol::BidiBrowsingContext::BrowsingContext> context;
        Vector<RealmIdentifier> owners;
        HashSet<Inspector::Protocol::BidiBrowsingContext::BrowsingContext> associatedTopLevelContexts;
        bool creationNotified { false };
        std::optional<WebCore::FrameIdentifier> frameIdentifier;
    };

    SWIFT_UNSAFE BidiScriptAgent(WebAutomationSession&, Inspector::BackendDispatcher&);
    ~BidiScriptAgent() override;

    // Inspector::BidiScriptBackendDispatcherHandler methods.
    void addPreloadScript(const String& functionDeclaration, RefPtr<JSON::Array>&& optionalArguments, RefPtr<JSON::Array>&& optionalContexts, const String& optionalSandbox, RefPtr<JSON::Array>&& optionalUserContexts, Inspector::CommandCallback<String>&&) override;
    void removePreloadScript(const String& script, Inspector::CommandCallback<void>&&) override;
    void callFunction(const String& functionDeclaration, bool awaitPromise, Ref<JSON::Object>&& target, RefPtr<JSON::Array>&& optionalArguments, std::optional<Inspector::Protocol::BidiScript::ResultOwnership>&&, RefPtr<JSON::Object>&& optionalSerializationOptions, RefPtr<JSON::Object>&& optionalThis, std::optional<bool>&& optionalUserActivation, Inspector::CommandCallbackOf<Inspector::Protocol::BidiScript::EvaluateResultType, String, RefPtr<Inspector::Protocol::BidiScript::RemoteValue>, RefPtr<Inspector::Protocol::BidiScript::ExceptionDetails>>&&) override;
    void disown(Ref<JSON::Array>&& handles, Ref<JSON::Object>&& target, Inspector::CommandCallback<void>&&) override;
    void evaluate(const String& expression, bool awaitPromise, Ref<JSON::Object>&& target, std::optional<Inspector::Protocol::BidiScript::ResultOwnership>&&, RefPtr<JSON::Object>&& optionalSerializationOptions, std::optional<bool>&& optionalUserActivation, Inspector::CommandCallbackOf<Inspector::Protocol::BidiScript::EvaluateResultType, String, RefPtr<Inspector::Protocol::BidiScript::RemoteValue>, RefPtr<Inspector::Protocol::BidiScript::ExceptionDetails>>&&) override;
    void getRealms(const Inspector::Protocol::BidiBrowsingContext::BrowsingContext& optionalBrowsingContext, std::optional<Inspector::Protocol::BidiScript::RealmType>&& optionalRealmType, Inspector::CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::BidiScript::RealmInfo>>>&&) override;

    // Realm lifecycle events.
    void notifyRealmCreatedFromBrowsingContext(RealmIdentifier, WebCore::FrameIdentifier, Inspector::Protocol::BidiBrowsingContext::BrowsingContext, Inspector::Protocol::BidiBrowsingContext::BrowsingContext topLevelContext, const WebCore::SecurityOriginData&);
    void notifyRealmDestroyedFromBrowsingContext(RealmIdentifier, Inspector::Protocol::BidiBrowsingContext::BrowsingContext);
    void notifyRealmsDestroyedForProcess(WebCore::ProcessIdentifier);
    void notifyRealmCreatedFromWorker(const WorkerIdentifier&, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier, RealmIdentifier ownerRealmIdentifier, Inspector::Protocol::BidiBrowsingContext::BrowsingContext ownerBrowsingContext, const WebCore::SecurityOriginData&);
    void notifyRealmDestroyedFromWorker(const WorkerIdentifier&, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier, RealmIdentifier ownerRealmIdentifier);
    void removeDedicatedWorkerRealmsForBrowsingContext(const Inspector::Protocol::BidiBrowsingContext::BrowsingContext&);
    std::optional<bool> dedicatedWorkerRealmMatches(RealmIdentifier, const WorkerIdentifier&, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier ownerRealmIdentifier) const;

    // Lookup RealmIdentifier from browsing context (for UIProcess-initiated realm destruction).
    std::optional<RealmIdentifier> realmIdentifierForBrowsingContext(const String& browsingContext) const;

    // Emit events for all currently active realms (called when subscribing to script.realmCreated).
    void emitEventsForActiveRealms(const HashSet<String>& contextFilter = { });

    // Access active realms for realm destruction without WebFrameProxy.
    const HashMap<RealmIdentifier, RealmInfo>& activeRealms() const LIFETIME_BOUND { return m_activeRealms; }

    void executePreloadScriptsForContext(const String& browsingContext, const String& frameHandle);

private:
    void finishEvaluateBidiScriptResult(const String& realmID, Inspector::CommandResult<String>&&, Inspector::CommandCallbackOf<Inspector::Protocol::BidiScript::EvaluateResultType, String, RefPtr<Inspector::Protocol::BidiScript::RemoteValue>, RefPtr<Inspector::Protocol::BidiScript::ExceptionDetails>>&&);
    void processRealmsForPagesAsync(Deque<Ref<WebPageProxy>>&& pagesToProcess, std::optional<Inspector::Protocol::BidiScript::RealmType>&& optionalRealmType, std::optional<String>&& contextHandleFilter, Vector<RefPtr<Inspector::Protocol::BidiScript::RealmInfo>>&& accumulated, Inspector::CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::BidiScript::RealmInfo>>>&&);
    void removeActiveRealmsFromMirror(const BidiScriptAgentSupport::UInt64Vector& removedRealmPairs);

    WeakPtr<WebAutomationSession> m_session;
    const Ref<Inspector::BidiScriptBackendDispatcher> m_scriptDomainDispatcher;
    const std::unique_ptr<BidiScriptAgentSwiftState> m_swiftState;

    // Mirror of active realms for WebAutomationSession IPC checks.
    HashMap<RealmIdentifier, RealmInfo> m_activeRealms;
};

static_assert(!std::is_trivially_destructible_v<BidiScriptAgent>);

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
