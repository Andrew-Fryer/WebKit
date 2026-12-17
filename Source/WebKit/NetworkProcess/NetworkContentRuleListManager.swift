// Copyright (C) 2018 Apple Inc. All rights reserved.
// Copyright (C) 2026 Apple Inc. All rights reserved.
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

#if ENABLE_CONTENT_EXTENSIONS
internal import WebKit_Internal

/// The rule lists of each user content controller the network process was sent, by controller, and the tracking
/// prevention rule list.
@MainActor
private final class NetworkContentRuleListManagerState {
    var ruleListsByController: [UInt64: WebCore.ContentExtensions.ContentRuleListCollection] = [:]
    var trackingPreventionRuleLists: WebCore.ContentExtensions.ContentRuleListCollection?
    /// The callbacks waiting for each controller's rule lists, in the order they were asked for.
    var pendingCallbacks: [UInt64: [WebKit.NetworkContentRuleListManager.BackendCallbackBox]] = [:]

    nonisolated init() {
    }
}

extension WebCore.ContentExtensions.ContentRuleListCollection {
    fileprivate func add(_ compiledContentRuleList: WebKit.WebCompiledContentRuleList, identifier: WTF.String, baseURL: consuming WTF.URL) {
        assert(!identifier.isEmpty())
        guard !identifier.isEmpty() else {
            return
        }

        let contentExtension = WebCore.ContentExtensions.ContentExtension.create(
            identifier,
            consuming: WebKit.RefCompiledContentExtension(compiledContentRuleList),
            consuming: baseURL,
            .No
        )
        set(identifier, consuming: contentExtension)
    }
}

private let networkContentRuleListManagerStates = StateTable<NetworkContentRuleListManagerState>()

extension WebKit.NetworkContentRuleListManager {
    private var state: NetworkContentRuleListManagerState {
        networkContentRuleListManagerStates.withState(for: swiftKey()) { $0 }
    }

    @cxx
    @implementation
    func initializeState() {
        networkContentRuleListManagerStates.insert(for: swiftKey()) {
            NetworkContentRuleListManagerState()
        }
    }

    @cxx
    @implementation
    @MainActor
    static func destroyState(_ key: UInt64) {
        let state = networkContentRuleListManagerStates.withState(for: key) { $0 }
        let pendingCallbacks = state.pendingCallbacks
        networkContentRuleListManagerStates.remove(for: key)
        for callbackBox in pendingCallbacks.values.joined() {
            Self.call(callbackBox, with: nil)
        }
    }

    @cxx
    @implementation
    @MainActor
    func contentExtensionsBackend(
        _ identifier: WebKit.UserContentControllerIdentifier,
        _ callbackBox: WebKit.NetworkContentRuleListManager.BackendCallbackBox
    ) {
        let state = self.state
        if let ruleLists = state.ruleListsByController[identifier.toUInt64()] {
            Self.call(callbackBox, with: ruleLists)
            return
        }
        state.pendingCallbacks[identifier.toUInt64(), default: []].append(callbackBox)
        requestContentExtensionRules(identifier)
    }

    /// Calls the callback with a backend over `ruleLists`, or an empty backend when there are none, on the network
    /// process's main thread.
    @MainActor
    private static func call(
        _ callbackBox: WebKit.NetworkContentRuleListManager.BackendCallbackBox,
        with ruleLists: WebCore.ContentExtensions.ContentRuleListCollection?
    ) {
        unsafe WebKit.NetworkContentRuleListManager.callWithBackend(ruleLists, callbackBox) // U5(network main): per the doc comment.
    }

    @cxx
    @implementation
    @MainActor
    func addContentRuleLists(
        _ identifier: WebKit.UserContentControllerIdentifier,
        _ contentRuleLists: WebKit.NetworkContentRuleListManager.RuleListsWithBaseURLs
    ) {
        let state = self.state
        let ruleLists: WebCore.ContentExtensions.ContentRuleListCollection
        if let existingRuleLists = state.ruleListsByController[identifier.toUInt64()] {
            ruleLists = existingRuleLists
        } else {
            ruleLists = WebCore.ContentExtensions.ContentRuleListCollection.create().ptr()
            state.ruleListsByController[identifier.toUInt64()] = ruleLists
        }

        for index in 0..<contentRuleLists.size() {
            let ruleListWithBaseURL = contentRuleLists[index]
            let ruleListIdentifier = ruleListWithBaseURL.first.identifier
            guard let compiledContentRuleList = WebKit.WebCompiledContentRuleList.create(consuming: ruleListWithBaseURL.first).get() else {
                continue
            }
            ruleLists.add(compiledContentRuleList, identifier: ruleListIdentifier, baseURL: ruleListWithBaseURL.second)
        }

        for callbackBox in state.pendingCallbacks.removeValue(forKey: identifier.toUInt64()) ?? [] {
            Self.call(callbackBox, with: ruleLists)
        }
    }

    @cxx
    @implementation
    @MainActor
    func removeContentRuleList(_ identifier: WebKit.UserContentControllerIdentifier, _ name: WTF.String) {
        state.ruleListsByController[identifier.toUInt64()]?.remove(name)
    }

    @cxx
    @implementation
    @MainActor
    func removeAllContentRuleLists(_ identifier: WebKit.UserContentControllerIdentifier) {
        state.ruleListsByController[identifier.toUInt64()]?.clear()
    }

    @cxx
    @implementation
    @MainActor
    func remove(_ identifier: WebKit.UserContentControllerIdentifier) {
        state.ruleListsByController[identifier.toUInt64()] = nil
    }

    @cxx
    @implementation
    @MainActor
    func setTrackingPreventionContentRuleList(_ ruleListData: WebKit.OptionalWebCompiledContentRuleListData) {
        let state = self.state
        state.trackingPreventionRuleLists = nil
        guard let ruleListData = ruleListData.value else {
            return
        }

        let identifier = ruleListData.identifier
        guard let compiledContentRuleList = WebKit.WebCompiledContentRuleList.create(consuming: ruleListData).get() else {
            let log = WebKit.LogChannel.ResourceLoadStatistics().releaseLog
            log.error("NetworkContentRuleListManager::setTrackingPreventionContentRuleList: Failed to create rule list")
            return
        }

        let ruleLists = WebCore.ContentExtensions.ContentRuleListCollection.create().ptr()
        let noBaseURL = WTF.URL()
        ruleLists.add(compiledContentRuleList, identifier: identifier, baseURL: noBaseURL)
        state.trackingPreventionRuleLists = ruleLists
    }

    @cxx
    @implementation
    @MainActor
    func trackingPreventionRuleLists() -> WebKit.RefPtrContentRuleListCollection {
        WebKit.RefPtrContentRuleListCollection(state.trackingPreventionRuleLists)
    }
}
#endif
