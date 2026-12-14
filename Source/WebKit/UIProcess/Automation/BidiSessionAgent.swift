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

#if ENABLE_WEBDRIVER_BIDI

internal import WebKit_Internal
internal import wtf

private struct BidiEventSubscription {
    let id: Swift.String
    var events: UInt32
    let browsingContextIDs: Set<Swift.String>
    let userContextIDs: Set<Swift.String>

    var isGlobal: Bool {
        browsingContextIDs.isEmpty && userContextIDs.isEmpty
    }

    func matchesScope(_ browsingContexts: Set<Swift.String>) -> Bool {
        if isGlobal {
            return true
        }
        return !browsingContextIDs.isDisjoint(with: browsingContexts)
    }
}

private func equalsASCII(_ string: borrowing WTF.String, _ literal: Swift.String) -> Bool {
    let bytes: Span<UInt8> = literal.utf8.span
    let count = Int(string.length())
    guard count == bytes.count else {
        return false
    }
    if string.is8Bit() {
        let chars: Span<WTF.Latin1Character> = string.span8()
        for i in 0..<count where chars[i].value != bytes[i] {
            return false
        }
        return true
    }
    let chars: Span<UInt16> = string.checkedSpan16()
    for i in 0..<count where chars[i] != UInt16(bytes[i]) {
        return false
    }
    return true
}

private enum BidiEventCatalog {
    // Bitmask assignments for the 24 protocol-recognized BiDi events.
    static let browsingContextModuleMask: UInt32 = 0x0000_3FFF
    static let inputModuleMask: UInt32 = 1 << 14
    static let logModuleMask: UInt32 = 1 << 15
    static let networkModuleMask: UInt32 = 0x001F_0000
    static let scriptModuleMask: UInt32 = 0x00E0_0000
    static let realmCreatedBit: UInt32 = 1 << 22

    static func singleEventMask(_ name: borrowing WTF.String) -> UInt32 {
        switch Int(name.length()) {
        case 14:
            if equalsASCII(name, "log.entryAdded") { return 1 << 15 }
            if equalsASCII(name, "script.message") { return 1 << 21 }
        case 18:
            if equalsASCII(name, "network.fetchError") { return 1 << 18 }
        case 19:
            if equalsASCII(name, "script.realmCreated") { return 1 << 22 }
        case 20:
            if equalsASCII(name, "browsingContext.load") { return 1 << 7 }
            if equalsASCII(name, "network.authRequired") { return 1 << 16 }
        case 21:
            if equalsASCII(name, "script.realmDestroyed") { return 1 << 23 }
        case 22:
            if equalsASCII(name, "input.fileDialogOpened") { return 1 << 14 }
        case 23:
            if equalsASCII(name, "network.responseStarted") { return 1 << 20 }
        case 25:
            if equalsASCII(name, "network.beforeRequestSent") { return 1 << 17 }
            if equalsASCII(name, "network.responseCompleted") { return 1 << 19 }
        case 27:
            if equalsASCII(name, "browsingContext.downloadEnd") { return 1 << 3 }
        case 30:
            if equalsASCII(name, "browsingContext.contextCreated") { return 1 << 0 }
            if equalsASCII(name, "browsingContext.historyUpdated") { return 1 << 6 }
        case 32:
            if equalsASCII(name, "browsingContext.contextDestroyed") { return 1 << 1 }
            if equalsASCII(name, "browsingContext.domContentLoaded") { return 1 << 2 }
            if equalsASCII(name, "browsingContext.navigationFailed") { return 1 << 10 }
            if equalsASCII(name, "browsingContext.userPromptClosed") { return 1 << 12 }
            if equalsASCII(name, "browsingContext.userPromptOpened") { return 1 << 13 }
        case 33:
            if equalsASCII(name, "browsingContext.downloadWillBegin") { return 1 << 4 }
            if equalsASCII(name, "browsingContext.fragmentNavigated") { return 1 << 5 }
            if equalsASCII(name, "browsingContext.navigationAborted") { return 1 << 8 }
            if equalsASCII(name, "browsingContext.navigationStarted") { return 1 << 11 }
        case 35:
            if equalsASCII(name, "browsingContext.navigationCommitted") { return 1 << 9 }
        default:
            break
        }
        return 0
    }

    static func expandedEventMask(_ requestedName: borrowing WTF.String) -> UInt32 {
        switch Int(requestedName.length()) {
        case 3:
            if equalsASCII(requestedName, "log") { return logModuleMask }
        case 5:
            if equalsASCII(requestedName, "input") { return inputModuleMask }
        case 6:
            if equalsASCII(requestedName, "script") { return scriptModuleMask }
        case 7:
            if equalsASCII(requestedName, "network") { return networkModuleMask }
        case 15:
            if equalsASCII(requestedName, "browsingContext") { return browsingContextModuleMask }
        default:
            return singleEventMask(requestedName)
        }
        return 0
    }
}

private func jsonArrayBase(_ array: WTF.JSONImpl.Array) -> WTF.JSONImpl.ArrayBase {
    array
}

@_expose(Cxx)
final class BidiSessionAgentSwiftState {
    // https://w3c.github.io/webdriver-bidi/#events
    private var subscribedEventMask: UInt32 = 0
    private var globalSubscribedEventMask: UInt32 = 0
    private var eventSubscriptions: [Swift.String: BidiEventSubscription] = [:]

    @used
    init() {}

    @used
    func subscribe(
        _ events: WTF.JSONImpl.Array,
        _ contexts: WTF.JSONImpl.Array?,
        _ userContexts: WTF.JSONImpl.Array?,
        _ session: WebKit.WebAutomationSession?,
        _ outSubscriptionID: inout WTF.String
    ) -> WTF.String {
        let subscriptionID = WTF.createVersion4UUIDString()
        let eventsBase = jsonArrayBase(events)

        var expandedEvents: UInt32 = 0
        for index in 0..<eventsBase.length() {
            var eventName = WTF.String()
            _ = eventsBase.get(index).ptr().asString(&eventName)

            if eventName.isEmpty() {
                return WTF.String(fromUTF8: "InvalidParameter;Event name must be a valid string.")
            }
            let mask = BidiEventCatalog.expandedEventMask(eventName)
            if mask == 0 {
                return WTF.String(fromUTF8: "InvalidParameter;Unknown event or module name.")
            }
            expandedEvents |= mask
        }

        if contexts != nil && userContexts != nil {
            return WTF.String(fromUTF8: "InvalidParameter;Contexts and user contexts cannot be used together.")
        }

        if let userContexts {
            let userContextsBase = jsonArrayBase(userContexts)
            if userContextsBase.length() == 0 {
                return WTF.String(fromUTF8: "InvalidParameter;At least one user context must be provided.")
            }

            guard let session else {
                return WTF.String(fromUTF8: "InternalError")
            }

            for index in 0..<userContextsBase.length() {
                var userContext = WTF.String()
                if !userContextsBase.get(index).ptr().asString(&userContext) {
                    return WTF.String(fromUTF8: "InvalidParameter;User context must be a valid string.")
                }
                if !session.isValidUserContext(userContext) {
                    return WTF.String(fromUTF8: "NoSuchUserContext")
                }
            }

            // FIXME: Support by-userContext subscriptions
            // https://webkit.org/b/309502
            return WTF.String(fromUTF8: "NotImplemented;Subscriptions by userContext are not supported yet.")
        }

        var browsingContextIDs = Set<Swift.String>()
        if let contexts {
            let contextsBase = jsonArrayBase(contexts)
            if contextsBase.length() == 0 {
                return WTF.String(fromUTF8: "InvalidParameter;At least one browsing context must be provided.")
            }

            guard let session else {
                return WTF.String(fromUTF8: "InternalError")
            }

            for index in 0..<contextsBase.length() {
                var browsingContext = WTF.String()
                _ = contextsBase.get(index).ptr().asString(&browsingContext)
                if browsingContext.isEmpty() {
                    return WTF.String(fromUTF8: "InvalidParameter;Browsing context must be a valid non-empty string.")
                }

                var pageHandle = WTF.String()
                var errorProtocolString = WTF.String()
                if !WebKit.BidiSessionAgentSupport.extractPageHandle(session, browsingContext, &pageHandle, &errorProtocolString) {
                    return errorProtocolString
                }

                browsingContextIDs.insert(pageHandle.description)
            }
        }

        subscribedEventMask |= expandedEvents
        if browsingContextIDs.isEmpty {
            globalSubscribedEventMask |= expandedEvents
        }

        let subscriptionIDString = subscriptionID.description
        eventSubscriptions[subscriptionIDString] = BidiEventSubscription(
            id: subscriptionIDString,
            events: expandedEvents,
            browsingContextIDs: browsingContextIDs,
            userContextIDs: []
        )

        if (expandedEvents & BidiEventCatalog.realmCreatedBit) != 0 {
            guard let session else {
                return WTF.String(fromUTF8: "InternalError")
            }

            var contextVector = WebKit.BidiSessionAgentSupport.StringVector()
            for contextID in browsingContextIDs {
                contextVector.append(consuming: WTF.String(fromUTF8: contextID))
            }
            WebKit.BidiSessionAgentSupport.emitEventsForActiveRealms(session, contextVector)
        }

        outSubscriptionID = subscriptionID
        return WTF.String()
    }

    @used
    func unsubscribe(_ subscriptions: WTF.JSONImpl.Array?, _ events: WTF.JSONImpl.Array?) -> WTF.String {
        guard let subscriptions else {
            return unsubscribeByEventName(events)
        }

        let subscriptionsBase = jsonArrayBase(subscriptions)
        var subscriptionIDs: [Swift.String] = []
        subscriptionIDs.reserveCapacity(subscriptionsBase.length())

        for index in 0..<subscriptionsBase.length() {
            var subscriptionID = WTF.String()
            _ = subscriptionsBase.get(index).ptr().asString(&subscriptionID)
            if subscriptionID.isNull() {
                return WTF.String(fromUTF8: "InvalidParameter;Subscription ID must be a valid string.")
            }

            let idString = subscriptionID.description
            if eventSubscriptions[idString] == nil {
                return WTF.String(fromUTF8: "InvalidParameter;At least one subscription ID is unknown.")
            }

            subscriptionIDs.append(idString)
        }

        for id in subscriptionIDs {
            eventSubscriptions.removeValue(forKey: id)
        }

        rebuildEventMasks()
        return WTF.String()
    }

    @used
    func subscriptionMatchKindForEvent(_ eventName: borrowing WTF.String) -> UInt8 {
        let bit = BidiEventCatalog.singleEventMask(eventName)
        if (subscribedEventMask & bit) == 0 {
            return 0
        }
        if (globalSubscribedEventMask & bit) != 0 {
            return 1
        }
        return 2
    }

    @used
    func eventIsEnabled(_ eventName: borrowing WTF.String, _ browsingContexts: WebKit.BidiSessionAgentSupport.StringVector) -> Bool {
        // https://w3c.github.io/webdriver-bidi/#event-is-enabled
        let bit = BidiEventCatalog.singleEventMask(eventName)
        if (subscribedEventMask & bit) == 0 {
            return false
        }
        if (globalSubscribedEventMask & bit) != 0 {
            return true
        }

        var contextSet = Set<Swift.String>()
        let count = browsingContexts.size()
        if count > 0 {
            contextSet.reserveCapacity(count)
            for index in 0..<count {
                contextSet.insert(browsingContexts[index].description)
            }
        }

        for subscription in eventSubscriptions.values
        where (subscription.events & bit) != 0 && subscription.matchesScope(contextSet) {
            return true
        }

        return false
    }

    private func rebuildEventMasks() {
        var allMask: UInt32 = 0
        var globalMask: UInt32 = 0
        for subscription in eventSubscriptions.values {
            allMask |= subscription.events
            if subscription.isGlobal {
                globalMask |= subscription.events
            }
        }
        subscribedEventMask = allMask
        globalSubscribedEventMask = globalMask
    }

    private func unsubscribeByEventName(_ events: WTF.JSONImpl.Array?) -> WTF.String {
        guard let events else {
            return WTF.String(fromUTF8: "InvalidParameter;At least one event name must be provided.")
        }

        let eventsBase = jsonArrayBase(events)
        if eventsBase.length() == 0 {
            return WTF.String(fromUTF8: "InvalidParameter;At least one event name must be provided.")
        }

        var eventMask: UInt32 = 0
        for index in 0..<eventsBase.length() {
            var eventName = WTF.String()
            _ = eventsBase.get(index).ptr().asString(&eventName)

            if eventName.isEmpty() {
                return WTF.String(fromUTF8: "InvalidParameter;Event name must be a valid non-empty string.")
            }
            let mask = BidiEventCatalog.expandedEventMask(eventName)
            if mask == 0 {
                return WTF.String(fromUTF8: "InvalidParameter;Unknown event or module name.")
            }
            eventMask |= mask
        }

        var subscriptionsToKeep: [Swift.String: BidiEventSubscription] = [:]
        var matchedMask: UInt32 = 0
        var newSubscribedMask: UInt32 = 0
        var newGlobalSubscribedMask: UInt32 = 0

        for (id, subscription) in eventSubscriptions {
            let common = eventMask & subscription.events
            if common == 0 {
                subscriptionsToKeep[id] = subscription
                newSubscribedMask |= subscription.events
                if subscription.isGlobal {
                    newGlobalSubscribedMask |= subscription.events
                }
                continue
            }

            matchedMask |= common
            let remaining = subscription.events & ~common
            if remaining != 0 {
                var updatedSubscription = subscription
                updatedSubscription.events = remaining
                subscriptionsToKeep[id] = updatedSubscription
                newSubscribedMask |= remaining
                if updatedSubscription.isGlobal {
                    newGlobalSubscribedMask |= remaining
                }
            }
        }

        if matchedMask != eventMask {
            return WTF.String(fromUTF8: "InvalidParameter;Some events are not subscribed to.")
        }

        // Only modify the actual subscriptions after we validated all requested events.
        eventSubscriptions = subscriptionsToKeep
        subscribedEventMask = newSubscribedMask
        globalSubscribedEventMask = newGlobalSubscribedMask

        return WTF.String()
    }
}

#endif
