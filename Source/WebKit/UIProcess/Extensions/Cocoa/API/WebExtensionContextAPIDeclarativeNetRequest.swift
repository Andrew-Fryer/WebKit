// Copyright (C) 2023-2024 Apple Inc. All rights reserved.
// Copyright (C) 2024 Apple Inc. All rights reserved.
// Copyright (C) 2025 Igalia S.L. All rights reserved.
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

#if ENABLE_WK_WEB_EXTENSIONS
internal import WebKit_Internal.WebExtensionContext
internal import wtf

extension WebKit.WebExtensionContext {
    /// The static rulesets enabled now, in the order of the context's set of them.
    @cxx
    @implementation
    func declarativeNetRequestReplyWithEnabledRulesets(
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestRulesetIdentifiersReply
    ) {
        var handler = completionHandler.take()
        handler(consuming: declarativeNetRequestEnabledStaticRulesetIdentifiers())
    }

    /// Validates the rulesets to enable and then those to disable, checks the enabled-ruleset limit, and hands the
    /// change to the code that toggles the rulesets and reloads the rules.
    @cxx
    @implementation
    func declarativeNetRequestReplyToUpdateEnabledRulesets(
        _ rulesetIdentifiersToEnable: WebKit.WebExtensionContext.DeclarativeNetRequestRulesetIdentifiers,
        _ rulesetIdentifiersToDisable: WebKit.WebExtensionContext.DeclarativeNetRequestRulesetIdentifiers,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestResultReply
    ) {
        if let failure = enabledRulesetsUpdateFailure(enabling: rulesetIdentifiersToEnable, disabling: rulesetIdentifiersToDisable) {
            var handler = completionHandler.take()
            handler(consuming: failure)
            return
        }

        declarativeNetRequestApplyEnabledRulesets(rulesetIdentifiersToEnable, rulesetIdentifiersToDisable, completionHandler)
    }

    /// The reply to an update of the enabled rulesets that is not applied: the empty result for an empty update, or
    /// the first failure; nil when the update is applied.
    private func enabledRulesetsUpdateFailure(
        enabling rulesetIdentifiersToEnable: WebKit.WebExtensionContext.DeclarativeNetRequestRulesetIdentifiers,
        disabling rulesetIdentifiersToDisable: WebKit.WebExtensionContext.DeclarativeNetRequestRulesetIdentifiers
    ) -> WebKit.WebExtensionContext.DeclarativeNetRequestResult? {
        if rulesetIdentifiersToEnable.isEmpty() && rulesetIdentifiersToDisable.isEmpty() {
            return WebKit.WebExtensionContext.DeclarativeNetRequestResult()
        }

        let enableError = declarativeNetRequestInvalidRulesetIdentifierError(rulesetIdentifiersToEnable)
        if !enableError.isNull() {
            return Self.declarativeNetRequestFailure(enableError)
        }

        let disableError = declarativeNetRequestInvalidRulesetIdentifierError(rulesetIdentifiersToDisable)
        if !disableError.isNull() {
            return Self.declarativeNetRequestFailure(disableError)
        }

        // The counts are size_t: the subtraction wraps (&-), and the comparison is unsigned.
        let updatedCount =
            declarativeNetRequestEnabledRulesetCount() &- rulesetIdentifiersToDisable.size()
            &+ rulesetIdentifiersToEnable.size()
        if UInt(bitPattern: updatedCount) > UInt(bitPattern: Self.declarativeNetRequestMaximumNumberOfEnabledRulesets()) {
            return Self.declarativeNetRequestTooManyEnabledRulesetsFailure()
        }
        return nil
    }

    /// Saves whether the action count shows as badge text, clearing every tab's count when it stops showing.
    @cxx
    @implementation
    func declarativeNetRequestReplyToDisplayActionCountAsBadgeText(
        _ displayActionCountAsBadgeText: Bool,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestResultReply
    ) {
        var handler = completionHandler.take()
        if shouldDisplayBlockedResourceCountAsBadgeText() == displayActionCountAsBadgeText {
            handler(consuming: WebKit.WebExtensionContext.DeclarativeNetRequestResult())
            return
        }

        saveShouldDisplayBlockedResourceCountAsBadgeText(displayActionCountAsBadgeText)
        if !displayActionCountAsBadgeText {
            declarativeNetRequestClearBlockedResourceCounts()
        }

        handler(consuming: WebKit.WebExtensionContext.DeclarativeNetRequestResult())
    }

    /// Adds to a tab's blocked-resource count, failing when the tab is gone.
    @cxx
    @implementation
    func declarativeNetRequestReplyToIncrementActionCount(
        _ tabIdentifier: WebKit.WebExtensionTabIdentifier,
        _ increment: Double,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestResultReply
    ) {
        var handler = completionHandler.take()
        guard declarativeNetRequestIncrementActionCountIfTabExists(tabIdentifier, increment) else {
            handler(
                consuming: Self.declarativeNetRequestFailure(
                    WTF.String("declarativeNetRequest.setExtensionActionOptions()"),
                    WTF.String("tab not found")
                )
            )
            return
        }

        handler(consuming: WebKit.WebExtensionContext.DeclarativeNetRequestResult())
    }

    @cxx
    @implementation
    func declarativeNetRequestReplyWithDynamicRules(
        _ filter: WebKit.WebExtensionContext.DeclarativeNetRequestRuleIDs,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestRulesReply
    ) {
        declarativeNetRequestReplyWithRules(
            in: .Dynamic,
            matching: filter,
            apiName: WTF.String("declarativeNetRequest.getDynamicRules()"),
            completionHandler
        )
    }

    @cxx
    @implementation
    func declarativeNetRequestReplyToUpdateDynamicRules(
        _ rulesToAddJSON: WTF.String,
        _ ruleIDsToDelete: WebKit.WebExtensionContext.DeclarativeNetRequestRuleIDs,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestResultReply
    ) {
        declarativeNetRequestReplyToUpdateRules(
            in: .Dynamic,
            adding: rulesToAddJSON,
            deleting: ruleIDsToDelete,
            apiName: WTF.String("declarativeNetRequest.updateDynamicRules()"),
            tooManyRulesMessage: WTF.String(
                "Failed to add dynamic rules. Maximum number of dynamic and session rules exceeded."
            ),
            completionHandler
        )
    }

    @cxx
    @implementation
    func declarativeNetRequestReplyWithSessionRules(
        _ filter: WebKit.WebExtensionContext.DeclarativeNetRequestRuleIDs,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestRulesReply
    ) {
        declarativeNetRequestReplyWithRules(
            in: .Session,
            matching: filter,
            apiName: WTF.String("declarativeNetRequest.getSessionRules()"),
            completionHandler
        )
    }

    @cxx
    @implementation
    func declarativeNetRequestReplyToUpdateSessionRules(
        _ rulesToAddJSON: WTF.String,
        _ ruleIDsToDelete: WebKit.WebExtensionContext.DeclarativeNetRequestRuleIDs,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestResultReply
    ) {
        declarativeNetRequestReplyToUpdateRules(
            in: .Session,
            adding: rulesToAddJSON,
            deleting: ruleIDsToDelete,
            apiName: WTF.String("declarativeNetRequest.updateSessionRules()"),
            tooManyRulesMessage: WTF.String(
                "Failed to add session rules. Maximum number of dynamic and session rules exceeded."
            ),
            completionHandler
        )
    }
}

extension WebKit.WebExtensionContext {
    /// Replies with the stored rules whose identifiers are in the filter, in the filter's order.
    private func declarativeNetRequestReplyWithRules(
        in storageType: WebKit.WebExtensionDeclarativeNetRequestStorageType,
        matching filter: WebKit.WebExtensionContext.DeclarativeNetRequestRuleIDs,
        apiName: WTF.String,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestRulesReply
    ) {
        var ruleIDs = WebKit.WebExtensionContext.DeclarativeNetRequestRuleIDs()
        for index in 0..<filter.size() where declarativeNetRequestHasRule(storageType, filter[index]) {
            ruleIDs.append(consuming: filter[index])
        }

        declarativeNetRequestGetRulesFromStorage(storageType, apiName, ruleIDs, completionHandler)
    }

    /// Checks the update against the limit on dynamic and session rules together, and hands it to storage.
    private func declarativeNetRequestReplyToUpdateRules(
        in storageType: WebKit.WebExtensionDeclarativeNetRequestStorageType,
        adding rulesToAddJSON: WTF.String,
        deleting requestedRuleIDs: WebKit.WebExtensionContext.DeclarativeNetRequestRuleIDs,
        apiName: WTF.String,
        tooManyRulesMessage: WTF.String,
        _ completionHandler: WebKit.WebExtensionContext.DeclarativeNetRequestResultReply
    ) {
        let ruleIDsToDelete = declarativeNetRequestStoredRuleIDs(storageType, requestedRuleIDs)
        let rulesToAdd = Self.declarativeNetRequestRules(fromJSON: rulesToAddJSON) ?? WTF.JSONImpl.Array.create().get()
        let rulesToAddBase: WTF.JSONImpl.ArrayBase = rulesToAdd
        let rulesToAddCount = rulesToAddBase.length()

        if ruleIDsToDelete.isEmpty() && rulesToAddCount == 0 {
            var handler = completionHandler.take()
            handler(consuming: WebKit.WebExtensionContext.DeclarativeNetRequestResult())
            return
        }

        // The rules to delete are among the stored ones, so the count cannot overflow.
        let updatedRuleCount =
            declarativeNetRequestRuleCount(.Dynamic) + declarativeNetRequestRuleCount(.Session)
            &+ rulesToAddCount &- ruleIDsToDelete.size()
        if updatedRuleCount > Self.declarativeNetRequestMaximumNumberOfDynamicAndSessionRules() {
            var handler = completionHandler.take()
            handler(consuming: Self.declarativeNetRequestFailure(apiName, tooManyRulesMessage))
            return
        }

        updateDeclarativeNetRequestRulesInStorage(storageType, apiName, rulesToAdd, ruleIDsToDelete, completionHandler)
    }

    private static func declarativeNetRequestRules(fromJSON json: WTF.String) -> WTF.JSONImpl.Array? {
        guard !json.isEmpty() else {
            return nil
        }

        return WTF.JSONImpl.Value.parseJSONString(json).get()?.asArray().get()
    }
}
#endif
