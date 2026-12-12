// Copyright (C) 2014, 2015 Apple Inc. All rights reserved.
// Copyright (C) 2014-2021 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.ResourceLoadInfo
internal import wtf

// A rule is the smallest unit in a content rule list.
//
// It is composed of a trigger and an action. The trigger defines on what kind of content this rule should apply.
// The action defines what to perform on that content.

/// A string of a rule as WTF::String holds it: its UTF-16 code units.
///
/// Two different lone surrogates stay different, as WTF::String keys do, where Swift.String would repair both to
/// U+FFFD.
struct ContentRuleListString: Hashable {
    var codeUnits: [UInt16]

    init(codeUnits: [UInt16]) {
        self.codeUnits = codeUnits
    }

    var isEmpty: Bool {
        codeUnits.isEmpty
    }

    /// WTF::String::utf8(): UTF-8, with U+FFFD for each unpaired surrogate (ConversionMode::Lenient).
    var utf8: [UInt8] {
        var bytes: [UInt8] = []
        bytes.reserveCapacity(codeUnits.count)
        var iterator = codeUnits.makeIterator()
        var decoder = Unicode.UTF16()
        while true {
            switch decoder.decode(&iterator) {
            case .scalarValue(let scalar):
                Unicode.UTF8.encode(scalar) { bytes.append($0) }
            case .error:
                Unicode.UTF8.encode("\u{FFFD}") { bytes.append($0) }
            case .emptyInput:
                return bytes
            }
        }
    }
}

extension ContentRuleListString {
    /// The code units of a WTF string; a null string has none.
    init(_ string: borrowing WTF.String) {
        if string.is8Bit() {
            let latin1: Span<WTF.Latin1Character> = string.span8()
            self.init(codeUnits: (0..<latin1.count).map { UInt16(latin1[$0].value) })
        } else {
            let utf16: Span<UInt16> = string.checkedSpan16()
            self.init(codeUnits: (0..<utf16.count).map { utf16[$0] })
        }
    }

    /// Appends a WTF string's code units, read through its typed spans, as characters, or returns false if one is not
    /// ASCII.
    static func appendASCII(of string: borrowing WTF.String, to scalars: inout [Unicode.Scalar]) -> Bool {
        if string.is8Bit() {
            let latin1: Span<WTF.Latin1Character> = string.span8()
            for index in 0..<latin1.count where latin1[index].value >= 0x80 {
                return false
            }
            scalars.reserveCapacity(scalars.count + latin1.count)
            for index in 0..<latin1.count {
                scalars.append(Unicode.Scalar(latin1[index].value))
            }
            return true
        }
        let utf16: Span<UInt16> = string.checkedSpan16()
        for index in 0..<utf16.count where utf16[index] >= 0x80 {
            return false
        }
        scalars.reserveCapacity(scalars.count + utf16.count)
        for index in 0..<utf16.count {
            scalars.append(Unicode.Scalar(UInt8(truncatingIfNeeded: utf16[index])))
        }
        return true
    }
}

/// The loads a rule applies to: its URL filter, its resource flags and its condition, as the JSON's WTF strings.
struct ContentRuleListTrigger: Equatable {
    /// The top or frame URLs a rule applies to, or does not apply to, and the domains or URL filters that give them.
    enum Condition {
        case none
        case ifTopURL([WTF.String])
        case unlessTopURL([WTF.String])
        case ifFrameURL([WTF.String])
        case unlessFrameURL([WTF.String])

        /// The condition whose `ActionCondition` bits and strings the rules store.
        init(flag: UInt32, strings: [WTF.String]) {
            switch flag {
            case WebCore.ContentExtensions.ActionCondition.None.rawValue:
                assert(strings.isEmpty)
                self = .none
            case WebCore.ContentExtensions.ActionCondition.IfTopURL.rawValue: self = .ifTopURL(strings)
            case WebCore.ContentExtensions.ActionCondition.UnlessTopURL.rawValue: self = .unlessTopURL(strings)
            case WebCore.ContentExtensions.ActionCondition.IfFrameURL.rawValue: self = .ifFrameURL(strings)
            case WebCore.ContentExtensions.ActionCondition.UnlessFrameURL.rawValue: self = .unlessFrameURL(strings)
            default: preconditionFailure("A condition the rules never store.")
            }
        }

        /// The condition's `ActionCondition` bits.
        var flag: UInt32 {
            switch self {
            case .none: WebCore.ContentExtensions.ActionCondition.None.rawValue
            case .ifTopURL: WebCore.ContentExtensions.ActionCondition.IfTopURL.rawValue
            case .unlessTopURL: WebCore.ContentExtensions.ActionCondition.UnlessTopURL.rawValue
            case .ifFrameURL: WebCore.ContentExtensions.ActionCondition.IfFrameURL.rawValue
            case .unlessFrameURL: WebCore.ContentExtensions.ActionCondition.UnlessFrameURL.rawValue
            }
        }

        var strings: [WTF.String] {
            switch self {
            case .none: []
            case .ifTopURL(let strings), .unlessTopURL(let strings), .ifFrameURL(let strings), .unlessFrameURL(let strings):
                strings
            }
        }
    }

    var urlFilter: WTF.String
    var urlFilterIsCaseSensitive = false
    var topURLFilterIsCaseSensitive = false
    var frameURLFilterIsCaseSensitive = false
    /// The resource type, load type, load context and request method flags.
    var resourceFlags: UInt32 = 0
    var condition = Condition.none

    /// The resource flags and the condition's bits, as the rules store them.
    var flags: UInt32 {
        resourceFlags | condition.flag
    }

    var conditions: [WTF.String] {
        condition.strings
    }

    /// The hash WTF's `Hasher` computes for the trigger, which decides the order of a HashMap keyed by it.
    var wtfHash: UInt32 {
        var hasher = SuperFastHasher()
        hasher.add(urlFilterIsCaseSensitive)
        hasher.add(codeUnits: ContentRuleListString(urlFilter).codeUnits)
        hasher.add(flags)
        for condition in conditions {
            hasher.add(codeUnits: ContentRuleListString(condition).codeUnits)
        }
        return hasher.hash
    }

    /// Triggers are equal when their strings have the same code units, as WTF::String compares.
    static func == (lhs: Self, rhs: Self) -> Bool {
        lhs.urlFilterIsCaseSensitive == rhs.urlFilterIsCaseSensitive
            && lhs.topURLFilterIsCaseSensitive == rhs.topURLFilterIsCaseSensitive
            && lhs.frameURLFilterIsCaseSensitive == rhs.frameURLFilterIsCaseSensitive
            && lhs.flags == rhs.flags
            && ContentRuleListString(lhs.urlFilter) == ContentRuleListString(rhs.urlFilter)
            && lhs.conditions.map { ContentRuleListString($0) } == rhs.conditions.map { ContentRuleListString($0) }
    }
}

/// What a rule does to the loads its trigger matches.
enum ContentRuleListAction {
    case blockLoad
    case blockCookies
    case cssDisplayNoneSelector(ContentRuleListString)
    case notify(ContentRuleListString)
    case ignorePreviousRules
    case ignoreFollowingRules
    case makeHTTPS
    case modifyHeaders(ModifyHeaders)
    case redirect(Redirect)
    case reportIdentifier(rulesetIdentifier: ContentRuleListString, identifier: Double)
}

/// An action as the parser reads it: its strings stay the JSON's WTF strings.
///
/// It is a second enum beside `ContentRuleListAction` so that the parse copies no string.
enum ContentRuleListParsedAction {
    /// An action with no string of its own, or a modify-headers or redirect action.
    case action(ContentRuleListAction)
    case cssDisplayNoneSelector(WTF.String)
    case notify(WTF.String)
    case reportIdentifier(rulesetIdentifier: WTF.String, identifier: Double)
}

/// A rule list's rules, a column per field in Vectors, so that their memory is WebKit's allocator's and the JSON's
/// strings are never copied.
struct ContentRuleListRules: ~Copyable {
    /// Which of a rule's URL filters are case sensitive, stored in `caseSensitivity` by its raw value.
    private struct CaseSensitivity: OptionSet {
        let rawValue: UInt32

        static let urlFilter = CaseSensitivity(rawValue: 1 << 0)
        static let topURLFilter = CaseSensitivity(rawValue: 1 << 1)
        static let frameURLFilter = CaseSensitivity(rawValue: 1 << 2)
    }

    private var flags = UInt32Vector()
    private var caseSensitivity = UInt32Vector()
    private var urlFilters = StringVector()
    // The end of each rule's conditions in `conditions`; a rule's conditions start where the previous rule's end.
    private var conditionsEnds = UInt32Vector()
    private var conditions = StringVector()
    // Each action's kind, as its raw value.
    private var actionKinds = UInt32Vector()
    // A report-identifier action's identifier, as its bits, or a modify-headers or redirect action's index in
    // `otherActions`.
    private var actionPayloads = UInt64Vector()
    // A css-display-none action's selector, a notify action's notification or a report-identifier action's ruleset
    // identifier, and a null string for the other actions.
    private var actionStrings = StringVector()
    private var otherActions: [ContentRuleListAction] = []

    init() {}

    /// Room for `capacity` rules in each column a rule has one element of.
    mutating func reserveCapacity(_ capacity: Int) {
        flags.reserveCapacity(capacity)
        caseSensitivity.reserveCapacity(capacity)
        urlFilters.reserveCapacity(capacity)
        conditionsEnds.reserveCapacity(capacity)
        actionKinds.reserveCapacity(capacity)
        actionPayloads.reserveCapacity(capacity)
        actionStrings.reserveCapacity(capacity)
    }

    var count: Int { flags.count }
    var isEmpty: Bool { count == 0 }

    mutating func append(trigger: ContentRuleListTrigger, action: ContentRuleListParsedAction) {
        flags.append(trigger.flags)
        var caseSensitive: CaseSensitivity = []
        if trigger.urlFilterIsCaseSensitive {
            caseSensitive.insert(.urlFilter)
        }
        if trigger.topURLFilterIsCaseSensitive {
            caseSensitive.insert(.topURLFilter)
        }
        if trigger.frameURLFilterIsCaseSensitive {
            caseSensitive.insert(.frameURLFilter)
        }
        caseSensitivity.append(caseSensitive.rawValue)
        urlFilters.append(trigger.urlFilter)
        for condition in trigger.conditions {
            conditions.append(condition)
        }
        conditionsEnds.append(UInt32(conditions.count))
        switch action {
        case .action(let action):
            actionKinds.append(UInt32(action.kind.rawValue))
            switch action {
            case .modifyHeaders, .redirect:
                actionPayloads.append(UInt64(otherActions.count))
                otherActions.append(action)
            default:
                actionPayloads.append(0)
            }
            actionStrings.append(WTF.String())
        case .cssDisplayNoneSelector(let selector):
            actionKinds.append(UInt32(ContentRuleListActionKind.cssDisplayNoneSelector.rawValue))
            actionPayloads.append(0)
            actionStrings.append(selector)
        case .notify(let notification):
            actionKinds.append(UInt32(ContentRuleListActionKind.notify.rawValue))
            actionPayloads.append(0)
            actionStrings.append(notification)
        case .reportIdentifier(let rulesetIdentifier, let identifier):
            actionKinds.append(UInt32(ContentRuleListActionKind.reportIdentifier.rawValue))
            actionPayloads.append(identifier.bitPattern)
            actionStrings.append(rulesetIdentifier)
        }
    }

    func flags(at index: Int) -> UInt32 {
        flags[index]
    }

    func urlFilter(at index: Int) -> WTF.String {
        urlFilters[index]
    }

    func urlFilterIsCaseSensitive(at index: Int) -> Bool {
        CaseSensitivity(rawValue: caseSensitivity[index]).contains(.urlFilter)
    }

    func topURLFilterIsCaseSensitive(at index: Int) -> Bool {
        CaseSensitivity(rawValue: caseSensitivity[index]).contains(.topURLFilter)
    }

    func frameURLFilterIsCaseSensitive(at index: Int) -> Bool {
        CaseSensitivity(rawValue: caseSensitivity[index]).contains(.frameURLFilter)
    }

    /// The indices of the rule's conditions, for `condition(at:)`.
    func conditionIndices(at index: Int) -> Range<Int> {
        (index == 0 ? 0 : Int(conditionsEnds[index - 1]))..<Int(conditionsEnds[index])
    }

    func condition(at conditionIndex: Int) -> WTF.String {
        conditions[conditionIndex]
    }

    /// The rule's trigger, its strings shared with the rules'.
    func trigger(at index: Int) -> ContentRuleListTrigger {
        let ruleFlags = flags(at: index)
        return ContentRuleListTrigger(
            urlFilter: urlFilter(at: index),
            urlFilterIsCaseSensitive: urlFilterIsCaseSensitive(at: index),
            topURLFilterIsCaseSensitive: topURLFilterIsCaseSensitive(at: index),
            frameURLFilterIsCaseSensitive: frameURLFilterIsCaseSensitive(at: index),
            resourceFlags: ruleFlags & ~WebCore.ContentExtensions.ActionConditionMask,
            condition: .init(
                flag: ruleFlags & WebCore.ContentExtensions.ActionConditionMask,
                strings: conditionIndices(at: index).map { condition(at: $0) }
            )
        )
    }

    /// The rule's action, with its own copy of its strings' code units.
    func action(at index: Int) -> ContentRuleListAction {
        guard let kind = ContentRuleListActionKind(rawValue: UInt8(actionKinds[index])) else {
            preconditionFailure("An action kind the rules never store.")
        }
        return switch kind {
        case .blockLoad: .blockLoad
        case .blockCookies: .blockCookies
        case .cssDisplayNoneSelector: .cssDisplayNoneSelector(ContentRuleListString(actionStrings[index]))
        case .notify: .notify(ContentRuleListString(actionStrings[index]))
        case .ignorePreviousRules: .ignorePreviousRules
        case .ignoreFollowingRules: .ignoreFollowingRules
        case .makeHTTPS: .makeHTTPS
        case .modifyHeaders, .redirect: otherActions[Int(actionPayloads.span[index])]
        case .reportIdentifier:
            .reportIdentifier(
                rulesetIdentifier: ContentRuleListString(actionStrings[index]),
                identifier: Double(bitPattern: actionPayloads.span[index])
            )
        }
    }
}
