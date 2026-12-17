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

import Synchronization
internal import WebCore_Private.Core.ResourceLoadInfo

/// The matcher of one rule list in a collection, with the key of the `ContentExtension` it is for.
///
/// The matcher is built at the list's first match, which is the first time Swift is given the list's bytecode.
private struct ContentRuleListMatcherSlot {
    let contentExtensionKey: UInt64
    var matcher: ContentExtensionMatcher?

    init(contentExtensionKey: UInt64, matcher: consuming ContentExtensionMatcher?) {
        self.contentExtensionKey = contentExtensionKey
        self.matcher = matcher
    }

    /// Calls `body` with this slot's matcher, built first if it isn't yet.
    mutating func withMatcher<Result>(
        urlFiltersBytecode: Span<UInt8>,
        universalActions: Span<UInt64>,
        _ body: (inout ContentExtensionMatcher) -> Result
    ) -> Result {
        if matcher == nil {
            matcher = Self.makeMatcher(urlFiltersBytecode: urlFiltersBytecode, universalActions: universalActions)
        }
        // swift-format-ignore: NeverForceUnwrap
        return body(&matcher!)
    }

    private static func makeMatcher(
        urlFiltersBytecode: Span<UInt8>,
        universalActions keptUniversalActions: Span<UInt64>
    ) -> ContentExtensionMatcher {
        var matcher = ContentExtensionMatcher(urlFiltersBytecode: urlFiltersBytecode)
        // Drops the universal actions the global display-none style sheet applies.
        var kept = Set<UInt64>(minimumCapacity: keptUniversalActions.count)
        for index in keptUniversalActions.indices {
            kept.insert(keptUniversalActions[index])
        }
        matcher.removeUniversalActions { !kept.contains($0) }
        return matcher
    }
}

/// A collection's matchers, in the order of its `ordered(_:)` lists.
///
/// The table's lock is held only to find the entry; a match holds this entry's own lock, so collections used on
/// different threads don't wait for each other.
private final class ContentRuleListMatchers: Sendable {
    let slots: Mutex<[ContentRuleListMatcherSlot]>

    init(_ slots: consuming sending [ContentRuleListMatcherSlot]) {
        self.slots = Mutex(slots)
    }
}

private let contentRuleListMatchers = StateTable<ContentRuleListMatchers>()

extension WebCore.ContentExtensions.ContentRuleListCollection {
    /// The slots for the lists `ordered(_:)` now gives, reusing a matcher only for the same `ContentExtension` object:
    /// a list replaced under the same identifier gets a new matcher.
    ///
    /// Kept matchers are moved out of `existingSlots`, not copied.
    private func matcherSlots(reusing existingSlots: inout [ContentRuleListMatcherSlot]) -> [ContentRuleListMatcherSlot] {
        let count = orderedCount()
        var slots: [ContentRuleListMatcherSlot] = []
        slots.reserveCapacity(count)
        for index in 0..<count {
            let contentExtensionKey = ordered(index).swiftKey()
            var matcher: ContentExtensionMatcher? = nil
            if let existing = existingSlots.firstIndex(where: { $0.contentExtensionKey == contentExtensionKey }) {
                matcher = existingSlots[existing].matcher.take()
            }
            slots.append(ContentRuleListMatcherSlot(contentExtensionKey: contentExtensionKey, matcher: matcher))
        }
        return slots
    }

    /// Makes the matchers follow `ordered(_:)` after the lists change.
    ///
    /// The C++ has finished changing them: no lock is held while it does. A new list's matcher is built at its first
    /// match, under this collection's lock only.
    @cxx
    @implementation
    func updateMatchers() {
        guard let matchers = contentRuleListMatchers.state(for: swiftKey()) else {
            var noSlots: [ContentRuleListMatcherSlot] = []
            let slots = matcherSlots(reusing: &noSlots)
            contentRuleListMatchers.insert(for: swiftKey()) { ContentRuleListMatchers(slots) }
            return
        }
        // Rebuilt in place, under this collection's lock, so the old slots are not copied out and their matchers can
        // move.
        matchers.slots.withLock { slots in
            slots = matcherSlots(reusing: &slots)
        }
    }

    /// Gives `collection` this collection's matchers, before the C++ sets the lists of `collection`.
    ///
    /// Then `updateMatchers()` on `collection` finds them by their lists and builds none.
    @cxx
    @implementation
    func moveState(_ collection: WebCore.ContentExtensions.ContentRuleListCollection) {
        guard let matchers = contentRuleListMatchers.take(for: swiftKey()) else {
            return
        }
        contentRuleListMatchers.insert(for: collection.swiftKey()) { matchers }
    }

    @cxx
    @implementation
    static func destroyState(_ key: UInt64) {
        // Taken, not removed, so that the matchers are released after the table's lock.
        _ = contentRuleListMatchers.take(for: key)
    }

    /// The indices (locations without flags) of the actions the list at `index` applies to a load of `url`.
    ///
    /// They are taken before `IgnoreFollowingRules` and `IgnorePreviousRules` are applied: its URL filters' actions
    /// whose top or frame URL conditions hold, and then its universal actions. They are unsorted;
    /// `ContentRuleListActionOrder.apply` orders them.
    @cxx
    @implementation
    func actionLocations(
        _ index: Int,
        _ url: WTF.String,
        _ topURL: WTF.String,
        _ frameURL: WTF.String,
        _ flags: UInt32
    ) -> WebCore.ContentExtensions.ActionIndices {
        actionLocations(index, url: url, topURL: topURL, frameURL: frameURL, flags: flags)
    }

    /// `actionLocations(_:_:_:_:_:)` for URL strings of any kind, so that WTF strings and the characters of ones sent
    /// from another thread are matched by the same code.
    func actionLocations(
        _ index: Int,
        url: some ContentRuleListURLString,
        topURL: some ContentRuleListURLString,
        frameURL: some ContentRuleListURLString,
        flags: UInt32
    ) -> WebCore.ContentExtensions.ActionIndices {
        let list = matchingData(index)
        let collectionKey = list.collectionKey()
        let contentExtensionKey = list.contentExtensionKey()

        if contentRuleListMatchers.state(for: collectionKey) == nil {
            updateMatchers()
        }
        guard let matchers = contentRuleListMatchers.state(for: collectionKey) else {
            preconditionFailure("updateMatchers() inserts the collection's matchers")
        }
        return matchers.slots.withLock { slots in
            if index >= slots.count || slots[index].contentExtensionKey != contentExtensionKey {
                // A mutation that didn't update the matchers: rebuild the slots in place.
                slots = matcherSlots(reusing: &slots)
            }
            let urlFiltersBytecode: Span<UInt8> = list.urlFiltersBytecode()
            let universalActions: Span<UInt64> = list.universalActions()
            return slots[index]
                .withMatcher(urlFiltersBytecode: urlFiltersBytecode, universalActions: universalActions) {
                    matcher in
                    Self.locations(
                        &matcher,
                        urlFiltersBytecode: urlFiltersBytecode,
                        topURLFiltersBytecode: list.topURLFiltersBytecode(),
                        frameURLFiltersBytecode: list.frameURLFiltersBytecode(),
                        url: url,
                        topURL: topURL,
                        frameURL: frameURL,
                        flags: flags
                    )
                }
        }
    }

    private static func locations(
        _ matcher: inout ContentExtensionMatcher,
        urlFiltersBytecode: Span<UInt8>,
        topURLFiltersBytecode: Span<UInt8>,
        frameURLFiltersBytecode: Span<UInt8>,
        url: borrowing some ContentRuleListURLString,
        topURL: borrowing some ContentRuleListURLString,
        frameURL: borrowing some ContentRuleListURLString,
        flags: UInt32
    ) -> WebCore.ContentExtensions.ActionIndices {
        let matchedActions = url.urlFilterActions(&matcher, urlFiltersBytecode, flags: flags)

        // Unsorted locations without their flags.
        var locations = WebCore.ContentExtensions.ActionIndices()
        locations.reserveInitialCapacity(matchedActions.count + matcher.universalActions.count)

        // The top and frame URLs are matched only when an action's condition reads them.
        var topURLActions: DFABytecodeInterpreter.Actions?
        var frameURLActions: DFABytecodeInterpreter.Actions?
        for actionAndFlags in matchedActions {
            let condition = UInt32(truncatingIfNeeded: actionAndFlags >> 32) & WebCore.ContentExtensions.ActionConditionMask
            let conditionHolds: Bool
            switch condition {
            case WebCore.ContentExtensions.ActionCondition.IfTopURL.rawValue,
                WebCore.ContentExtensions.ActionCondition.UnlessTopURL.rawValue:
                let actions =
                    if let topURLActions {
                        topURLActions
                    } else {
                        matcher.topURLActions(topURLFiltersBytecode, topURLString: topURL)
                    }
                topURLActions = actions
                let matchesTopURL = actions.contains(actionAndFlags)
                conditionHolds = matchesTopURL == (condition == WebCore.ContentExtensions.ActionCondition.IfTopURL.rawValue)
            case WebCore.ContentExtensions.ActionCondition.IfFrameURL.rawValue,
                WebCore.ContentExtensions.ActionCondition.UnlessFrameURL.rawValue:
                let actions =
                    if let frameURLActions {
                        frameURLActions
                    } else {
                        matcher.frameURLActions(frameURLFiltersBytecode, frameURLString: frameURL)
                    }
                frameURLActions = actions
                let matchesFrameURL = actions.contains(actionAndFlags)
                conditionHolds =
                    matchesFrameURL == (condition == WebCore.ContentExtensions.ActionCondition.IfFrameURL.rawValue)
            default:
                conditionHolds = true
            }
            if conditionHolds {
                locations.append(consuming: UInt32(truncatingIfNeeded: actionAndFlags))
            }
        }
        for action in matcher.universalActions {
            locations.append(consuming: UInt32(truncatingIfNeeded: action))
        }
        return locations
    }
}
