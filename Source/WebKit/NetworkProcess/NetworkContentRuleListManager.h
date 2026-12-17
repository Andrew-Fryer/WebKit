/*
 * Copyright (C) 2018 Apple Inc. All rights reserved.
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

#if ENABLE(CONTENT_EXTENSIONS)

#include "SwiftStateKey.h"
#include "UserContentControllerIdentifier.h"
#include "WebCompiledContentRuleListData.h"
#include <WebCore/ContentExtensionsBackend.h>
#include <WebCore/ContentRuleListCollection.h>
#include <wtf/RefCountable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/WeakRef.h>

namespace IPC {
class Connection;
class Decoder;
}

namespace WebKit {

class NetworkProcess;

// FIXME: (rdar://170854276) Swift cannot name a class template specialization, so these aliases name the ones it needs.
using RefPtrContentRuleListCollection = RefPtr<WebCore::ContentExtensions::ContentRuleListCollection>;
using RefCompiledContentExtension = Ref<WebCore::ContentExtensions::CompiledContentExtension>;
using OptionalWebCompiledContentRuleListData = std::optional<WebCompiledContentRuleListData>;

// Swift holds the manager only by strong references, counted by ref() and deref() on its NetworkProcess, which owns it
// by value; that count is atomic.
class SWIFT_PRIVATE_FILEID("WebKit/NetworkContentRuleListManager.swift") NetworkContentRuleListManager : public SwiftStateKey {
public:
    NetworkContentRuleListManager(NetworkProcess&);
    ~NetworkContentRuleListManager();

    void didReceiveMessage(IPC::Connection&, IPC::Decoder&);

    using BackendCallback = CompletionHandler<void(WebCore::ContentExtensions::ContentExtensionsBackend&)>;
    // The box is made, kept and called on the network process's main thread, and is called once.
    using BackendCallbackBox = CompletionHandlerBox<void(WebCore::ContentExtensions::ContentExtensionsBackend&)>;
    void contentExtensionsBackend(UserContentControllerIdentifier identifier, BackendCallback&& callback) { contentExtensionsBackend(identifier, BackendCallbackBox::create(WTF::move(callback)).get()); }

    SWIFT_UNSAFE SWIFT_MAIN_ACTOR void contentExtensionsBackend(UserContentControllerIdentifier, BackendCallbackBox&);
    SWIFT_UNSAFE static void callWithBackend(WebCore::ContentExtensions::ContentRuleListCollection* WTF_NULLABLE, BackendCallbackBox&);

    SWIFT_MAIN_ACTOR void setTrackingPreventionContentRuleList(OptionalWebCompiledContentRuleListData);
    SWIFT_MAIN_ACTOR RefPtrContentRuleListCollection trackingPreventionRuleLists();

    NODELETE SWIFT_UNSAFE void ref() const;
    SWIFT_UNSAFE void deref() const;

    // The rule lists AddContentRuleLists carries, each with its extension base URL. Public so that the member's Swift
    // implementation, which cannot be private (a private Swift implementation is emitted with local linkage), can name it.
    using RuleListsWithBaseURLs = Vector<std::pair<WebCompiledContentRuleListData, URL>>;

private:
    SWIFT_MAIN_ACTOR void addContentRuleLists(UserContentControllerIdentifier, RuleListsWithBaseURLs);
    SWIFT_MAIN_ACTOR void removeContentRuleList(UserContentControllerIdentifier, String name);
    SWIFT_MAIN_ACTOR void removeAllContentRuleLists(UserContentControllerIdentifier);
    SWIFT_MAIN_ACTOR void remove(UserContentControllerIdentifier);

    void initializeState();
    // Calls each kept callback with an empty backend, as the manager is destroyed on the network process's main thread.
    SWIFT_MAIN_ACTOR static void destroyState(uint64_t swiftKey);
    void requestContentExtensionRules(UserContentControllerIdentifier);

    WeakRef<NetworkProcess> m_networkProcess;
} SWIFT_SHARED_REFERENCE(.ref, .deref);

} // namespace WebKit

#endif // ENABLE(CONTENT_EXTENSIONS)
