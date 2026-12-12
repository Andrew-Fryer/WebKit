// Copyright (C) 2014, 2015 Apple Inc. All rights reserved.
// Copyright (C) 2014-2025 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.ContentExtensionsBackend
internal import WebCore_Private.Core.ContentRuleListCollection
internal import WebCore_Private.Core.ContentRuleListResults
internal import WebCore_Private.Core.HTTPHeaderMap
internal import WebCore_Private.Core.ResourceLoadInfo
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.RegularExpression
#else
internal import WebCore_Private.Core.RegularExpression
#endif

/// The order in which a rule list's matched actions apply to a load.
enum ContentRuleListActionOrder {
    /// The locations in the order they apply, and whether an `IgnorePreviousRules` action applied.
    ///
    /// The locations are sorted, then cut at the first `IgnoreFollowingRules` action, then start after the last
    /// `IgnorePreviousRules` action. Only each action's index byte is read.
    static func apply(
        to unorderedLocations: Span<UInt32>,
        serializedActions: Span<UInt8>
    ) -> (locations: ArraySlice<UInt32>, sawIgnorePreviousRules: Bool) {
        var locations = (0..<unorderedLocations.count).map { unorderedLocations[$0] }
        if locations.count <= insertionSortLimit {
            var span = locations.mutableSpan
            insertionSort(&span)
        } else {
            locations.sort()
        }
        let ignoreFollowingRules = ContentRuleListAction.ignoreFollowingRules.serializedIndex
        let ignorePreviousRules = ContentRuleListAction.ignorePreviousRules.serializedIndex
        if let end = locations.firstIndex(where: { serializedActions[Int($0)] == ignoreFollowingRules }) {
            locations.removeSubrange(end...)
        }
        guard let last = locations.lastIndex(where: { serializedActions[Int($0)] == ignorePreviousRules }) else {
            return (locations[...], false)
        }
        return (locations[(last + 1)...], true)
    }

    /// The longest list sorted by `insertionSort(_:)`; a load matches a few dozen actions.
    static let insertionSortLimit = 64

    /// Sorts `values` ascending, each value held while the larger ones before it move up one place.
    ///
    /// The values are integers, so equal ones cannot be told apart and the order is the one `sort()` gives.
    static func insertionSort(_ values: inout MutableSpan<UInt32>) {
        guard values.count > 1 else {
            return
        }
        for index in 1..<values.count {
            let value = values[index]
            var hole = index
            while hole > 0, values[hole - 1] > value {
                values[hole] = values[hole - 1]
                hole -= 1
            }
            values[hole] = value
        }
    }
}

extension WebCore.ContentExtensions.ContentRuleListActionTypes {
    /// Adds the actions at `locations`, reading each one's index byte only.
    ///
    /// An index past the last action type reads as `blockLoad`, as `DeserializedContentRuleListAction` reads it.
    mutating func add(_ locations: some Sequence<UInt32>, serializedActions: Span<UInt8>) {
        for location in locations {
            switch ContentRuleListActionKind(rawValue: serializedActions[Int(location)]) {
            case .blockCookies:
                blocksCookies = true
            case .makeHTTPS:
                makesHTTPS = true
            case .cssDisplayNoneSelector, .notify, .ignorePreviousRules, .ignoreFollowingRules, .modifyHeaders, .redirect,
                .reportIdentifier:
                break
            case .blockLoad, nil:
                blocksLoad = true
            }
        }
    }
}

/// The redirect a load takes from its rule lists, the first that applies.
struct ContentRuleListWinningRedirect {
    let redirect: ContentRuleListAction.Redirect
    let extensionBaseURLGroup: UInt32
}

/// A load's decision, built from its rule lists in order, with the redirect it takes from them.
///
/// Noncopyable, so the decision's vectors are moved out by `finish()` rather than copied.
struct ContentRuleListLoadDecisionBuilder: ~Copyable {
    private var decision = WebCore.ContentExtensions.ContentRuleListLoadDecision()
    private var winningRedirect: ContentRuleListWinningRedirect?

    /// A builder for the decision of `listCount` rule lists.
    init(listCount: Int) {
        decision.results.reserveCapacity(listCount)
    }

    /// Adds the decisions of one rule list's actions, in the order they apply.
    mutating func add(
        _ actions: some Sequence<DeserializedContentRuleListAction>,
        of list: WebCore.ContentExtensions.ContentRuleListLoadInput,
        sawIgnorePreviousRules: Bool,
        urlIsUpgradable: Bool
    ) {
        var result = WebCore.ContentExtensions.ContentRuleListLoadDecision.Result()
        result.sawIgnorePreviousRules = sawIgnorePreviousRules
        for deserialized in actions {
            switch deserialized.action {
            case .blockLoad:
                if decision.redirected {
                    continue
                }
                decision.blockedLoad = true
                result.blockedLoad = true
            case .blockCookies:
                decision.blockedCookies = true
                result.blockedCookies = true
            case .cssDisplayNoneSelector:
                addEffect(.DisplayNoneSelector, deserialized)
            case .notify:
                decision.hasNotifications = true
                addEffect(.Notification, deserialized)
            case .makeHTTPS:
                if urlIsUpgradable {
                    decision.madeHTTPS = true
                    result.madeHTTPS = true
                }
            case .ignorePreviousRules, .ignoreFollowingRules:
                preconditionFailure()
            case .modifyHeaders:
                if list.allowsActiveActions {
                    result.modifiedHeaders = true
                    addEffect(.ModifyHeaders, deserialized)
                }
            case .redirect(let redirect):
                // Only the highest priority redirect applies, but same-priority redirects that only remove query parameters compose.
                if let winning = winningRedirect {
                    if redirect.priority != winning.redirect.priority
                        || winning.extensionBaseURLGroup != list.extensionBaseURLGroup
                        || !redirect.onlyRemovesQueryParameters || !winning.redirect.onlyRemovesQueryParameters
                    {
                        continue
                    }
                }
                if list.allowsActiveActions {
                    if decision.blockedLoad {
                        continue
                    }
                    result.redirected = true
                    decision.redirected = true
                    if winningRedirect == nil {
                        winningRedirect = ContentRuleListWinningRedirect(
                            redirect: redirect,
                            extensionBaseURLGroup: list.extensionBaseURLGroup
                        )
                    }
                    addEffect(.Redirect, deserialized)
                }
            case .reportIdentifier:
                addEffect(.ReportIdentifier, deserialized)
            }
        }
        decision.results.append(consuming: result)
    }

    /// The decision of the rule lists added so far.
    consuming func finish() -> WebCore.ContentExtensions.ContentRuleListLoadDecision {
        decision
    }

    /// Adds an effect of the action, built as the C++ value its caller applies.
    private mutating func addEffect(
        _ type: WebCore.ContentExtensions.ContentRuleListLoadDecision.EffectType,
        _ deserialized: DeserializedContentRuleListAction
    ) {
        decision.effects.append(
            consuming: WebCore.ContentExtensions.ContentRuleListLoadDecision.Effect(
                type: type,
                result: UInt32(truncatingIfNeeded: decision.results.size()),
                action: deserialized.cxxValue
            )
        )
    }
}

extension ContentRuleListAction.Redirect {
    /// Whether the redirect only removes query parameters, so that redirects of the same priority compose.
    var onlyRemovesQueryParameters: Bool {
        guard case .urlTransform(let transform) = target else {
            return false
        }
        guard transform.fragment == nil, transform.host == nil, transform.password == nil, transform.path == nil else {
            return false
        }
        guard transform.port == nil, transform.scheme == nil, transform.username == nil else {
            return false
        }
        guard case .transform(let queryTransform) = transform.query else {
            return false
        }
        return queryTransform.addOrReplaceParameters.isEmpty && !queryTransform.removeParameters.isEmpty
    }
}

extension WebCore.ContentExtensions.ContentRuleListCollection {
    /// The actions the list at `index` applies to a load of `url`, in the order they apply.
    @cxx
    @implementation
    func orderedActions(
        _ index: Int,
        _ url: WTF.String,
        _ topURL: WTF.String,
        _ frameURL: WTF.String,
        _ flags: UInt32
    ) -> WebCore.ContentExtensions.OrderedActions {
        let unorderedLocations = actionLocations(index, url, topURL, frameURL, flags)
        let list = matchingData(index)
        let serializedActions: Span<UInt8> = list.serializedActions()
        let order = ContentRuleListActionOrder.apply(
            to: unorderedLocations.span(),
            serializedActions: serializedActions
        )
        var result = WebCore.ContentExtensions.OrderedActions()
        result.sawIgnorePreviousRules = order.sawIgnorePreviousRules
        result.actions.reserveCapacity(order.locations.count)
        for location in order.locations {
            result.actions.append(consuming: DeserializedContentRuleListAction(serializedActions, location: location).cxxValue)
        }
        return result
    }

    /// The types of the actions every list applies to a load of `url`.
    @cxx
    @implementation
    func actionTypes(
        _ url: WTF.String,
        _ topURL: WTF.String,
        _ frameURL: WTF.String,
        _ flags: UInt32
    ) -> WebCore.ContentExtensions.ContentRuleListActionTypes {
        actionTypes(url: url, topURL: topURL, frameURL: frameURL, flags: flags)
    }

    private func actionTypes(
        url: some ContentRuleListURLString,
        topURL: some ContentRuleListURLString,
        frameURL: some ContentRuleListURLString,
        flags: UInt32
    ) -> WebCore.ContentExtensions.ContentRuleListActionTypes {
        var actionTypes = WebCore.ContentExtensions.ContentRuleListActionTypes()
        for index in 0..<orderedCount() {
            let unorderedLocations = actionLocations(index, url: url, topURL: topURL, frameURL: frameURL, flags: flags)
            let list = matchingData(index)
            let serializedActions: Span<UInt8> = list.serializedActions()
            let order = ContentRuleListActionOrder.apply(
                to: unorderedLocations.span(),
                serializedActions: serializedActions
            )
            actionTypes.add(order.locations, serializedActions: serializedActions)
        }
        return actionTypes
    }

    /// The types of the actions every list applies to the load `info` describes, or none where no list applies to it:
    /// with no lists, or for an invalid or data URL.
    @cxx
    @implementation
    func actionTypesForLoad(
        _ info: WebCore.ContentExtensions.ResourceLoadInfo
    ) -> WebCore.ContentExtensions.ContentRuleListActionTypes {
        let flags = flagsForMatching(info)
        guard flags != 0 else {
            return WebCore.ContentExtensions.ContentRuleListActionTypes()
        }
        return actionTypes(info.resourceURL.stringCopy(), info.mainDocumentURL.stringCopy(), info.frameURL.stringCopy(), flags)
    }

    /// The flags the URLs of the load `info` describes are matched with, or 0 where no list applies to it: with no
    /// lists, or for an invalid or data URL.
    @cxx
    @implementation
    func flagsForMatching(_ info: WebCore.ContentExtensions.ResourceLoadInfo) -> UInt32 {
        guard !isEmpty(), info.resourceURL.isValid(), !info.resourceURL.protocolIsData() else {
            return 0
        }
        // The matching algorithm assumes the input is ASCII, as a decoded URL is.
        assert(info.resourceURL.stringCopy().containsOnlyASCII())
        let resourceFlags = info.resourceFlags
        assert(resourceFlags & WebCore.ContentExtensions.ActionConditionMask == 0)
        return resourceFlags | WebCore.ContentExtensions.ActionConditionMask
    }

    /// Whether a list's actions block the load `info` describes.
    @cxx
    @implementation
    func shouldBlockLoad(_ info: WebCore.ContentExtensions.ResourceLoadInfo) -> Bool {
        actionTypesForLoad(info).blocksLoad
    }

    /// The types of the actions every list applies to a load of `url`, given as the characters of the load's URL
    /// strings so that it can be matched on another thread, or none where no list applies to it.
    ///
    /// `url` is nil for a load no list applies to, of an invalid or a data URL; `resourceFlags` are the load's
    /// resource type, load type, load context and request method.
    func actionTypesForLoad(
        url: URLCharacters?,
        mainDocumentURL: URLCharacters?,
        frameURL: URLCharacters?,
        resourceFlags: UInt32
    ) -> WebCore.ContentExtensions.ContentRuleListActionTypes {
        guard !isEmpty(), let url else {
            return WebCore.ContentExtensions.ContentRuleListActionTypes()
        }
        // The matching algorithm assumes the input is ASCII, as a decoded URL is.
        assert((0..<url.count).allSatisfy { url[$0] < 0x80 })
        assert(resourceFlags & WebCore.ContentExtensions.ActionConditionMask == 0)
        // A null WTF string's characters are an empty 8-bit span.
        return actionTypes(
            url: url,
            topURL: mainDocumentURL ?? .latin1([]),
            frameURL: frameURL ?? .latin1([]),
            flags: resourceFlags | WebCore.ContentExtensions.ActionConditionMask
        )
    }

    /// Whether a list's actions block a load, given as in `actionTypesForLoad(url:mainDocumentURL:frameURL:resourceFlags:)`.
    func shouldBlockLoad(
        url: URLCharacters?,
        mainDocumentURL: URLCharacters?,
        frameURL: URLCharacters?,
        resourceFlags: UInt32
    ) -> Bool {
        actionTypesForLoad(url: url, mainDocumentURL: mainDocumentURL, frameURL: frameURL, resourceFlags: resourceFlags)
            .blocksLoad
    }

    /// What the actions of `lists` decide for a load of `url`, as the backend applies them.
    @cxx
    @implementation
    func loadDecision(
        _ lists: WebCore.ContentExtensions.ContentRuleListLoadInputs,
        _ urlIsUpgradable: Bool,
        _ url: WTF.String,
        _ topURL: WTF.String,
        _ frameURL: WTF.String,
        _ flags: UInt32
    ) -> WebCore.ContentExtensions.ContentRuleListLoadDecision {
        // FIXME: Read the span of the by-value parameter itself when Swift does not reject it, in an @implementation
        // function, as escaping the parameter's scope.
        let inputList = lists
        let inputs: Span<WebCore.ContentExtensions.ContentRuleListLoadInput> = inputList.span()
        var builder = ContentRuleListLoadDecisionBuilder(listCount: inputs.count)
        for i in 0..<inputs.count {
            let input = inputs[i]
            let unorderedLocations = actionLocations(input.index, url, topURL, frameURL, flags)
            let list = matchingData(input.index)
            let serializedActions: Span<UInt8> = list.serializedActions()
            let order = ContentRuleListActionOrder.apply(
                to: unorderedLocations.span(),
                serializedActions: serializedActions
            )
            let actions = order.locations.map { DeserializedContentRuleListAction(serializedActions, location: $0) }
            builder.add(
                actions,
                of: input,
                sawIgnorePreviousRules: order.sawIgnorePreviousRules,
                urlIsUpgradable: urlIsUpgradable
            )
        }
        return builder.finish()
    }

    /// What a load's modify-headers actions, sorted highest priority first, and its redirect actions do to a request
    /// with `url` and `headerFields`.
    @cxx
    @implementation
    static func requestRewrite(
        _ url: WTF.URL,
        _ headerFields: WebCore.HTTPHeaderMap,
        _ modifyHeadersActions: WebCore.ContentExtensions.ModifyHeadersActions,
        _ redirectActions: WebCore.ContentExtensions.RedirectActionsWithBaseURLs
    ) -> WebCore.ContentExtensions.ContentRuleListRequestRewrite {
        var rewrite = WebCore.ContentExtensions.ContentRuleListRequestRewrite()
        var headers = ContentRuleListRequestHeaders(fields: headerFields)
        for actionIndex in 0..<Int(modifyHeadersActions.size()) {
            let requestHeaders = modifyHeadersActions[actionIndex].requestHeaders
            for infoIndex in 0..<Int(requestHeaders.size()) {
                headers.apply(requestHeaders[infoIndex])
            }
        }
        for edit in headers.edits {
            rewrite.headerEdits.append(consuming: edit)
        }
        var redirectedURL = url
        for index in 0..<Int(redirectActions.size()) {
            let pair = redirectActions[index]
            redirectedURL = pair.first.redirectedURL(redirectedURL, extensionBaseURL: pair.second)
            rewrite.redirectedURLs.append(consuming: redirectedURL)
        }
        return rewrite
    }
}

/// A request's header fields as a load's modify-headers actions change them, and the changes in order.
///
/// The first operation applied to a header name decides the later ones: after a set or a remove, no other operation
/// applies to it; after an append, only appends do. Names are told apart as WTF strings are, by their code units.
struct ContentRuleListRequestHeaders {
    private var fields: WebCore.HTTPHeaderMap
    private var firstOperations: [ContentRuleListString: WebCore.ContentExtensions.ModifyHeadersAction.ModifyHeadersOperationType] = [:]
    private(set) var edits: [WebCore.ContentExtensions.ContentRuleListRequestRewrite.HeaderEdit] = []

    init(fields: WebCore.HTTPHeaderMap) {
        self.fields = fields
    }

    mutating func apply(_ info: WebCore.ContentExtensions.ModifyHeadersAction.ModifyHeaderInfo) {
        let header = info.operationHeader()
        let key = ContentRuleListString(header)
        let previous = firstOperations[key]
        switch info.operationType() {
        case .Append:
            if previous == .Remove {
                return
            }
            let existing = fields.valueForName(header)
            let value = info.operationValue()
            if existing.isEmpty() {
                set(header, value)
            } else {
                let joined = ContentRuleListString(existing).codeUnits + [0x3B, 0x20] + ContentRuleListString(value).codeUnits
                set(header, WTF.String(joined.span))
            }
            if previous == nil {
                firstOperations[key] = .Append
            }
        case .Set:
            if previous != nil {
                return
            }
            set(header, info.operationValue())
            firstOperations[key] = .Set
        case .Remove:
            if previous != nil {
                return
            }
            _ = fields.remove(header)
            var edit = WebCore.ContentExtensions.ContentRuleListRequestRewrite.HeaderEdit()
            edit.name = header
            edit.remove = true
            edits.append(edit)
            firstOperations[key] = .Remove
        case .Unknown:
            preconditionFailure()
        @unknown default:
            preconditionFailure()
        }
    }

    private mutating func set(_ header: WTF.String, _ value: WTF.String) {
        fields.set(header, value)
        var edit = WebCore.ContentExtensions.ContentRuleListRequestRewrite.HeaderEdit()
        edit.name = header
        edit.value = value
        edits.append(edit)
    }
}

extension WebCore.ContentExtensions.RedirectAction {
    /// The URL a load of `url` is redirected to by this action of a list with `extensionBaseURL`.
    fileprivate func redirectedURL(_ url: WTF.URL, extensionBaseURL: WTF.URL) -> WTF.URL {
        switch kind() {
        case .ExtensionPath:
            var redirected = extensionBaseURL
            redirected.setPathString(extensionPathOrURL())
            return redirected
        case .RegexSubstitution:
            return regexSubstitutionAction().substitutedURL(url)
        case .URLTransform:
            return urlTransformAction().transformedURL(url)
        case .URL:
            return WTF.URL.fromAbsoluteString(extensionPathOrURL())
        @unknown default:
            preconditionFailure()
        }
    }
}

extension WebCore.ContentExtensions.RedirectAction.RegexSubstitutionAction {
    /// The URL the substitution gives for `url`, or `url` where the filter does not match or the result is not a
    /// valid URL.
    ///
    /// The filter runs as `url.match(new RegExp(regexFilter))` does in JavaScript: a filter that is not a
    /// valid expression matches as `/null/`, an unmatched group is "undefined", a group is cut at its first unpaired
    /// surrogate, and `\0` to `\9` are replaced in that order, each in the substitution as the earlier ones left it.
    fileprivate func substitutedURL(_ url: WTF.URL) -> WTF.URL {
        var regularExpression = JSC.Yarr.RegularExpression.withPattern(regexFilter)
        if !regularExpression.isValid() {
            regularExpression = JSC.Yarr.RegularExpression.withPattern(WTF.String(swiftString: "null"))
        }
        let groups = regularExpression.matchWithSubpatterns(url.stringCopy())
        if groups.isEmpty() {
            return url
        }
        var substitution = ContentRuleListString(regexSubstitution).codeUnits
        for index in 0..<min(10, Int(groups.size())) {
            let group = groups[index]
            let replacement: [UInt16]
            if group.isNull() {
                replacement = Array("undefined".utf16)
            } else {
                replacement = Self.cutAtFirstUnpairedSurrogate(ContentRuleListString(group).codeUnits)
            }
            substitution = Self.replacingAll(in: substitution, [0x5C, 0x30 + UInt16(index)], with: replacement)
        }
        let replacementURL = WTF.URL.fromAbsoluteString(WTF.String(substitution.span))
        return replacementURL.isValid() ? replacementURL : url
    }

    private static func cutAtFirstUnpairedSurrogate(_ units: [UInt16]) -> [UInt16] {
        var index = 0
        while index < units.count {
            let unit = units[index]
            if Unicode.UTF16.isLeadSurrogate(unit), index + 1 < units.count, Unicode.UTF16.isTrailSurrogate(units[index + 1]) {
                index += 2
                continue
            }
            if Unicode.UTF16.isLeadSurrogate(unit) || Unicode.UTF16.isTrailSurrogate(unit) {
                return Array(units[..<index])
            }
            index += 1
        }
        return units
    }

    /// `units` with every occurrence of `target`, found from the start without overlapping, replaced.
    private static func replacingAll(in units: [UInt16], _ target: [UInt16], with replacement: [UInt16]) -> [UInt16] {
        var result: [UInt16] = []
        result.reserveCapacity(units.count)
        var index = 0
        while index < units.count {
            if index + target.count <= units.count, units[index..<(index + target.count)].elementsEqual(target) {
                result.append(contentsOf: replacement)
                index += target.count
            } else {
                result.append(units[index])
                index += 1
            }
        }
        return result
    }
}

extension WebCore.ContentExtensions.RedirectAction.URLTransformAction {
    /// `url` with each part this transform gives replaced.
    ///
    /// A null part is left as it is; an empty fragment removes the fragment, and an empty query removes the query.
    fileprivate func transformedURL(_ url: WTF.URL) -> WTF.URL {
        var transformed = url
        if !fragment.isNull() {
            if fragment.isEmpty() {
                transformed.removeFragmentIdentifier()
            } else {
                transformed.setFragmentIdentifierString(fragment.substring(1))
            }
        }
        if !host.isNull() {
            _ = transformed.setHostString(host)
        }
        if !password.isNull() {
            transformed.setPasswordString(password)
        }
        if !path.isNull() {
            transformed.setPathString(path)
        }
        if let newPort = Optional(fromCxx: port) {
            transformed.setPort(newPort)
        }
        if hasQueryTransform() {
            transformed = queryTransformValue().transformedURL(transformed)
        } else {
            let query = replacementQuery()
            if !query.isNull() {
                transformed.setQueryString(query.isEmpty() ? WTF.String() : query)
            }
        }
        if !scheme.isNull() {
            _ = transformed.setProtocolString(scheme)
        }
        if !username.isNull() {
            transformed.setUserString(username)
        }
        return transformed
    }
}

extension WebCore.ContentExtensions.RedirectAction.URLTransformAction.QueryTransform {
    /// `url` with this transform's parameters removed, replaced and added.
    ///
    /// `url` is returned as it is where it has no query or the transform changes nothing. Removing takes precedence
    /// over replacing, and adding over both.
    fileprivate func transformedURL(_ url: WTF.URL) -> WTF.URL {
        if !url.hasQuery() {
            return url
        }
        var keysToRemove: Set<ContentRuleListString> = []
        for index in 0..<Int(removeParams.size()) {
            keysToRemove.insert(ContentRuleListString(removeParams[index]))
        }
        var keysToAdd: [(key: [UInt16], value: [UInt16])] = []
        var keysToReplace: [ContentRuleListString: [UInt16]] = [:]
        for index in 0..<Int(addOrReplaceParams.size()) {
            let parameter = addOrReplaceParams[index]
            let key = ContentRuleListString(parameter.key)
            let value = ContentRuleListString(parameter.value).codeUnits
            if parameter.replaceOnly {
                // The first replacement of a key wins, as HashMap::add keeps it.
                if keysToReplace[key] == nil {
                    keysToReplace[key] = value
                }
            } else {
                keysToAdd.append((key.codeUnits, value))
            }
        }

        var modifiedQuery = false
        var transformedQuery: [UInt16] = []
        let pieces = url.queryString().split(UInt16(UInt8(ascii: "&")))
        for pieceIndex in 0..<Int(pieces.size()) {
            let piece = pieces[pieceIndex]
            guard let nameAndValue = Optional(fromCxx: WTF.URLParser.parseQueryNameAndValueString(piece)) else {
                continue
            }
            let key = ContentRuleListString(nameAndValue.key)
            if key.isEmpty {
                continue
            }
            if keysToRemove.contains(key) {
                modifiedQuery = true
                continue
            }
            if !transformedQuery.isEmpty {
                transformedQuery.append(0x26)
            }
            if let replacement = keysToReplace[key] {
                modifiedQuery = true
                transformedQuery += key.codeUnits + [0x3D] + replacement
                continue
            }
            transformedQuery += ContentRuleListString(piece).codeUnits
        }
        for (key, value) in keysToAdd {
            if !transformedQuery.isEmpty {
                transformedQuery.append(0x26)
            }
            transformedQuery += key + [0x3D] + value
            modifiedQuery = true
        }
        if !modifiedQuery {
            return url
        }
        var transformed = url
        // An empty query keeps its "?".
        transformed.setQueryString(transformedQuery.isEmpty ? WTF.String(swiftString: "") : WTF.String(transformedQuery.span))
        return transformed
    }
}

// MARK: C++ values

extension ContentRuleListString {
    /// The WTF string of these code units: an empty string, not a null one, when there are none.
    fileprivate var wtfString: WTF.String {
        codeUnits.isEmpty ? WTF.String(swiftString: "") : WTF.String(codeUnits.span)
    }
}

extension DeserializedContentRuleListAction {
    /// The action as the C++ value the backend and the testing interface read.
    var cxxValue: WebCore.ContentExtensions.DeserializedAction {
        typealias Action = WebCore.ContentExtensions.DeserializedAction
        switch action {
        case .blockLoad:
            return Action.makeBlockLoad(actionID)
        case .blockCookies:
            return Action.makeBlockCookies(actionID)
        case .cssDisplayNoneSelector(let selector):
            return Action.makeCSSDisplayNoneSelector(actionID, selector.wtfString)
        case .notify(let notification):
            return Action.makeNotify(actionID, notification.wtfString)
        case .ignorePreviousRules:
            return Action.makeIgnorePreviousRules(actionID)
        case .ignoreFollowingRules:
            return Action.makeIgnoreFollowingRules(actionID)
        case .makeHTTPS:
            return Action.makeMakeHTTPS(actionID)
        case .modifyHeaders(let modifyHeaders):
            return Action.makeModifyHeaders(actionID, modifyHeaders.cxxValue)
        case .redirect(let redirect):
            return Action.makeRedirect(actionID, redirect.cxxValue)
        case .reportIdentifier(let rulesetIdentifier, let identifier):
            return Action.makeReportIdentifier(actionID, rulesetIdentifier.wtfString, identifier)
        }
    }
}

extension ContentRuleListAction.ModifyHeaders {
    fileprivate var cxxValue: WebCore.ContentExtensions.ModifyHeadersAction {
        .init(
            consuming: Self.cxxValue(of: requestHeaders),
            consuming: Self.cxxValue(of: responseHeaders),
            priority
        )
    }

    private static func cxxValue(
        of operations: [Operation]
    ) -> WebCore.ContentExtensions.ModifyHeadersAction.ModifyHeaderInfos {
        var infos = WebCore.ContentExtensions.ModifyHeadersAction.ModifyHeaderInfos()
        infos.reserveCapacity(operations.count)
        for operation in operations {
            infos.append(consuming: operation.cxxValue)
        }
        return infos
    }
}

extension ContentRuleListAction.ModifyHeaders.Operation {
    fileprivate var cxxValue: WebCore.ContentExtensions.ModifyHeadersAction.ModifyHeaderInfo {
        typealias Info = WebCore.ContentExtensions.ModifyHeadersAction.ModifyHeaderInfo
        switch self {
        case .append(let header, let value):
            return Info.makeAppend(header.wtfString, value.wtfString)
        case .set(let header, let value):
            return Info.makeSet(header.wtfString, value.wtfString)
        case .remove(let header):
            return Info.makeRemove(header.wtfString)
        }
    }
}

extension ContentRuleListAction.Redirect {
    fileprivate var cxxValue: WebCore.ContentExtensions.RedirectAction {
        typealias Action = WebCore.ContentExtensions.RedirectAction
        switch target {
        case .extensionPath(let extensionPath):
            return Action.makeExtensionPath(extensionPath.wtfString, priority)
        case .regexSubstitution(let substitution, let regexFilter):
            return Action.makeRegexSubstitution(substitution.wtfString, regexFilter.wtfString, priority)
        case .urlTransform(let transform):
            return Action.makeURLTransform(transform.cxxValue, priority)
        case .url(let url):
            return Action.makeURL(url.wtfString, priority)
        }
    }
}

extension ContentRuleListAction.Redirect.URLTransform {
    /// The transform; each component it leaves unchanged is a null string.
    fileprivate var cxxValue: WebCore.ContentExtensions.RedirectAction.URLTransformAction {
        var transform = WebCore.ContentExtensions.RedirectAction.URLTransformAction()
        transform.fragment = fragment?.wtfString ?? WTF.String()
        transform.host = host?.wtfString ?? WTF.String()
        transform.password = password?.wtfString ?? WTF.String()
        transform.path = path?.wtfString ?? WTF.String()
        transform.scheme = scheme?.wtfString ?? WTF.String()
        transform.username = username?.wtfString ?? WTF.String()
        switch port {
        case .set(let port):
            transform.port = .init(.init(port))
        case .remove:
            transform.port = .init(.init())
        case nil:
            break
        }
        switch query {
        case .string(let query):
            transform.setQuery(query.wtfString)
        case .transform(let queryTransform):
            transform.setQueryTransform(queryTransform.cxxValue)
        case nil:
            break
        }
        return transform
    }
}

extension ContentRuleListAction.Redirect.QueryTransform {
    fileprivate var cxxValue: WebCore.ContentExtensions.RedirectAction.URLTransformAction.QueryTransform {
        var transform = WebCore.ContentExtensions.RedirectAction.URLTransformAction.QueryTransform()
        for parameter in addOrReplaceParameters {
            transform.addOrReplaceParams.append(
                consuming: .init(
                    key: parameter.key.wtfString,
                    replaceOnly: parameter.replaceOnly,
                    value: parameter.value.wtfString
                )
            )
        }
        for parameter in removeParameters {
            transform.removeParams.append(consuming: parameter.wtfString)
        }
        return transform
    }
}

// MARK: Console messages

extension WebCore.ContentExtensions {
    // FIXME: Move the ADVANCED_PRIVACY_PROTECTIONS check to Swift when WebCore passes the condition to Swift.
    /// The console message for a load a known tracker list blocked, or a null string when none did.
    ///
    /// The C++ calls it only where `ADVANCED_PRIVACY_PROTECTIONS` is enabled, a condition the build does not pass to
    /// Swift.
    @cxx
    @implementation
    public static func customTrackerBlockingMessage(
        _ results: WebCore.ContentRuleListResults,
        _ requestURL: WTF.URL,
        _ documentURL: WTF.URL
    ) -> WTF.String {
        let prefix = Array("com.apple.".utf16)
        let suffix = Array(".TrackingResourceRequestContentBlocker".utf16)
        let blockedKnownTracker = (0..<Int(results.results.size()))
            .contains { index in
                let identifierAndResult = results.results[index]
                guard identifierAndResult.second.blockedLoad else {
                    return false
                }
                let identifier = ContentRuleListString(identifierAndResult.first).codeUnits
                return identifier.starts(with: prefix) && identifier.count >= suffix.count
                    && identifier.suffix(suffix.count).elementsEqual(suffix)
            }
        guard blockedKnownTracker else {
            return WTF.String()
        }
        var message = Array("Blocked connection to known tracker".utf16)
        if !requestURL.isEmpty() {
            message.append(0x20)
            message += ContentRuleListString(requestURL.stringCopy()).codeUnits
            if !documentURL.isEmpty() {
                message += Array(" in frame displaying ".utf16)
                message += ContentRuleListString(documentURL.stringCopy()).codeUnits
            }
        }
        return WTF.String(message.span)
    }
}
