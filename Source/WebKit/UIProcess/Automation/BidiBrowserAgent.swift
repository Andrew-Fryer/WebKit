// Copyright (C) 2025 Microsoft Corporation. All rights reserved.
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

private let defaultUserContextID = "default"

private let uppercaseHexDigits: [UInt8] = [
    0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
    0x38, 0x39, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46,
]

private func userContextIDProtocolString(for sessionID: UInt64) -> Swift.String {
    var bytes: [UInt8] = []
    bytes.reserveCapacity(16)
    for nibbleIndex in stride(from: 60, through: 0, by: -4) {
        let nibble = Int((sessionID >> nibbleIndex) & 0xF)
        bytes.append(uppercaseHexDigits[nibble])
    }
    return Swift.String(decoding: bytes, as: Unicode.UTF8.self)
}

private struct PendingUserContextDeletion {
    var pageCount: UInt64
    let callbackID: UInt64
}

@_expose(Cxx)
struct BidiBrowserDidCreatePageAction {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var shouldRememberDefaultDataStoreValue = false
    fileprivate var shouldClosePageValue = false

    @used
    func shouldRememberDefaultDataStore() -> Bool { shouldRememberDefaultDataStoreValue }
    @used
    func shouldClosePage() -> Bool { shouldClosePageValue }
}

@_expose(Cxx)
struct BidiBrowserWillClosePageResult {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var completedValue = false
    fileprivate var completedUserContextIDValue = WTF.String()
    fileprivate var callbackIDValue: UInt64 = 0

    @used
    func completed() -> Bool { completedValue }
    @used
    func completedUserContextID() -> WTF.String { completedUserContextIDValue }
    @used
    func callbackID() -> UInt64 { callbackIDValue }
}

@_expose(Cxx)
struct BidiBrowserRemoveUserContextPlan {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self

    fileprivate var errorValue = WTF.String()
    fileprivate var callbackIDValue: UInt64 = 0
    fileprivate var completeImmediatelyValue = false

    @used
    func error() -> WTF.String { errorValue }
    @used
    func callbackID() -> UInt64 { callbackIDValue }
    @used
    func completeImmediately() -> Bool { completeImmediatelyValue }
}

@_expose(Cxx)
final class BidiBrowserAgentSwiftState {
    private var activeUserContextIDs: Set<Swift.String> = []
    private var pendingDeletions: [Swift.String: PendingUserContextDeletion] = [:]
    private var nextCallbackID: UInt64 = 1

    @used
    init() {}

    @used
    func didCreatePage(
        _ sessionID: UInt64,
        _ isControlledByAutomation: Bool,
        _ hasDefaultDataStore: Bool
    ) -> BidiBrowserDidCreatePageAction {
        // Remember the default user context's data store, so that it can still be found after its last page closes.
        let shouldRemember =
            !hasDefaultDataStore
            && isControlledByAutomation
            && userContextID(for: sessionID) == defaultUserContextID

        let contextID = userContextIDProtocolString(for: sessionID)
        guard var deletion = pendingDeletions[contextID] else {
            return BidiBrowserDidCreatePageAction(
                shouldRememberDefaultDataStoreValue: shouldRemember,
                shouldClosePageValue: false
            )
        }

        deletion.pageCount += 1
        pendingDeletions[contextID] = deletion
        return BidiBrowserDidCreatePageAction(
            shouldRememberDefaultDataStoreValue: shouldRemember,
            shouldClosePageValue: true
        )
    }

    @used
    func willClosePage(_ sessionID: UInt64) -> BidiBrowserWillClosePageResult {
        let contextID = userContextIDProtocolString(for: sessionID)
        guard var deletion = pendingDeletions[contextID] else {
            return BidiBrowserWillClosePageResult()
        }

        deletion.pageCount -= 1
        if deletion.pageCount > 0 {
            pendingDeletions[contextID] = deletion
            return BidiBrowserWillClosePageResult()
        }

        pendingDeletions.removeValue(forKey: contextID)
        return BidiBrowserWillClosePageResult(
            completedValue: true,
            completedUserContextIDValue: WTF.String(fromUTF8: contextID),
            callbackIDValue: deletion.callbackID
        )
    }

    @used
    func isValidUserContext(_ userContextID: consuming WTF.String) -> Bool {
        if userContextID.isEmpty() {
            return false
        }

        let contextID = userContextID.description
        if contextID == defaultUserContextID {
            return true
        }

        return activeUserContextIDs.contains(contextID)
    }

    @used
    func isDefaultUserContext(_ userContextID: consuming WTF.String) -> Bool {
        userContextID.description == defaultUserContextID
    }

    @used
    func userContextForSessionID(_ sessionID: UInt64) -> WTF.String {
        WTF.String(fromUTF8: userContextID(for: sessionID))
    }

    @used
    func findDefaultDataStorePageIndex(_ candidatePages: WebKit.BidiBrowsingContextAgent.PageRefPtrVector) -> Int32 {
        // The session's first pages can predate it, so look for an automation page in the default user context.
        // Pages that automation does not control can share the process pool and use the browser's own data
        // store (for example in Safari), so they are never used.
        for index in 0..<candidatePages.size() {
            guard let page = candidatePages[index].get() else {
                continue
            }

            if page.isControlledByAutomation() && userContextID(for: page.sessionID().toUInt64()) == defaultUserContextID {
                return Int32(index)
            }
        }
        return -1
    }

    @used
    func registerCreatedUserContext(_ sessionID: UInt64) -> WTF.String {
        let contextID = userContextIDProtocolString(for: sessionID)
        activeUserContextIDs.insert(contextID)
        return WTF.String(fromUTF8: contextID)
    }

    @used
    func allUserContextIDs() -> WebKit.BidiBrowserAgentSupport.StringVector {
        var result = WebKit.BidiBrowserAgentSupport.StringVector()
        result.append(consuming: WTF.String(fromUTF8: defaultUserContextID))
        for contextID in activeUserContextIDs {
            result.append(consuming: WTF.String(fromUTF8: contextID))
        }
        return result
    }

    @used
    func beginRemoveUserContext(
        _ userContextID: consuming WTF.String,
        _ pageCount: UInt64
    ) -> BidiBrowserRemoveUserContextPlan {
        let contextID = userContextID.description

        // https://www.w3.org/TR/webdriver-bidi/#command-browser-removeUserContext step 2.
        if contextID == defaultUserContextID {
            return BidiBrowserRemoveUserContextPlan(
                errorValue: WTF.String(fromUTF8: "InvalidParameter;Cannot delete default user context.")
            )
        }

        // https://www.w3.org/TR/webdriver-bidi/#command-browser-removeUserContext step 4.
        guard activeUserContextIDs.remove(contextID) != nil else {
            return BidiBrowserRemoveUserContextPlan(
                errorValue: WTF.String(fromUTF8: "InvalidParameter;no such user context")
            )
        }

        if pageCount == 0 {
            return BidiBrowserRemoveUserContextPlan(completeImmediatelyValue: true)
        }

        let callbackID = nextCallbackID
        nextCallbackID += 1
        pendingDeletions[contextID] = PendingUserContextDeletion(pageCount: pageCount, callbackID: callbackID)
        return BidiBrowserRemoveUserContextPlan(callbackIDValue: callbackID)
    }

    private func userContextID(for sessionID: UInt64) -> Swift.String {
        let contextID = userContextIDProtocolString(for: sessionID)
        // A user context that browser.removeUserContext is closing is still the page's user context, not the default one.
        if activeUserContextIDs.contains(contextID) || pendingDeletions[contextID] != nil {
            return contextID
        }
        return defaultUserContextID
    }
}

#endif
