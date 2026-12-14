// Copyright (C) 2016-2026 Apple Inc. All rights reserved.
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

internal import Synchronization
internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private let defaultPageLoadTimeoutSeconds = 300.0
private let maxSafeIntegerDouble = 9_007_199_254_740_991.0
private let maxKnownNodeReferencesPerFrame = 10_000

private func jsonArrayBase(_ array: WTF.JSONImpl.Array) -> WTF.JSONImpl.ArrayBase {
    array
}

// MARK: - Protocol Error Helpers

private func protocolErrorName(_ error: Inspector.`Protocol`.Automation.ErrorMessage) -> Swift.String {
    switch error {
    case .InternalError:
        return "InternalError"
    case .Timeout:
        return "Timeout"
    case .JavaScriptError:
        return "JavaScriptError"
    case .JavaScriptTimeout:
        return "JavaScriptTimeout"
    case .WindowNotFound:
        return "WindowNotFound"
    case .FrameNotFound:
        return "FrameNotFound"
    case .NodeNotFound:
        return "NodeNotFound"
    case .StaleNode:
        return "StaleNode"
    case .InvalidNodeIdentifier:
        return "InvalidNodeIdentifier"
    case .InvalidElementState:
        return "InvalidElementState"
    case .NoJavaScriptDialog:
        return "NoJavaScriptDialog"
    case .NotImplemented:
        return "NotImplemented"
    case .MissingParameter:
        return "MissingParameter"
    case .InvalidParameter:
        return "InvalidParameter"
    case .InvalidSelector:
        return "InvalidSelector"
    case .ElementNotInteractable:
        return "ElementNotInteractable"
    case .ElementNotSelectable:
        return "ElementNotSelectable"
    case .ScreenshotError:
        return "ScreenshotError"
    case .UnexpectedAlertOpen:
        return "UnexpectedAlertOpen"
    case .TargetOutOfBounds:
        return "TargetOutOfBounds"
    case .UnableToLoadExtension:
        return "UnableToLoadExtension"
    case .UnableToUnloadExtension:
        return "UnableToUnloadExtension"
    case .NoSuchExtension:
        return "NoSuchExtension"
    case .NoSuchUserContext:
        return "NoSuchUserContext"
    case .NoSuchScript:
        return "NoSuchScript"
    case .NoSuchHistoryEntry:
        return "NoSuchHistoryEntry"
    case .NodeIsNotAnElement:
        return "NodeIsNotAnElement"
    case .UnableToSetFileInput:
        return "UnableToSetFileInput"
    case .NoSuchHandle:
        return "NoSuchHandle"
    case .NoSuchStoragePartition:
        return "NoSuchStoragePartition"
    case .UnderspecifiedStoragePartition:
        return "UnderspecifiedStoragePartition"
    case .UnableToSetCookie:
        return "UnableToSetCookie"
    @unknown default:
        return "InternalError"
    }
}

private func parseProtocolErrorMessage(_ raw: Swift.String) -> Inspector.`Protocol`.Automation.ErrorMessage? {
    switch raw {
    case "InternalError":
        return .InternalError
    case "Timeout":
        return .Timeout
    case "JavaScriptError":
        return .JavaScriptError
    case "JavaScriptTimeout":
        return .JavaScriptTimeout
    case "WindowNotFound":
        return .WindowNotFound
    case "FrameNotFound":
        return .FrameNotFound
    case "NodeNotFound":
        return .NodeNotFound
    case "StaleNode":
        return .StaleNode
    case "InvalidNodeIdentifier":
        return .InvalidNodeIdentifier
    case "InvalidElementState":
        return .InvalidElementState
    case "NoJavaScriptDialog":
        return .NoJavaScriptDialog
    case "NotImplemented":
        return .NotImplemented
    case "MissingParameter":
        return .MissingParameter
    case "InvalidParameter":
        return .InvalidParameter
    case "InvalidSelector":
        return .InvalidSelector
    case "ElementNotInteractable":
        return .ElementNotInteractable
    case "ElementNotSelectable":
        return .ElementNotSelectable
    case "ScreenshotError":
        return .ScreenshotError
    case "UnexpectedAlertOpen":
        return .UnexpectedAlertOpen
    case "TargetOutOfBounds":
        return .TargetOutOfBounds
    case "UnableToLoadExtension":
        return .UnableToLoadExtension
    case "UnableToUnloadExtension":
        return .UnableToUnloadExtension
    case "NoSuchExtension":
        return .NoSuchExtension
    case "NoSuchUserContext":
        return .NoSuchUserContext
    case "NoSuchScript":
        return .NoSuchScript
    case "NoSuchHistoryEntry":
        return .NoSuchHistoryEntry
    case "NodeIsNotAnElement":
        return .NodeIsNotAnElement
    case "UnableToSetFileInput":
        return .UnableToSetFileInput
    case "NoSuchHandle":
        return .NoSuchHandle
    case "NoSuchStoragePartition":
        return .NoSuchStoragePartition
    case "UnderspecifiedStoragePartition":
        return .UnderspecifiedStoragePartition
    case "UnableToSetCookie":
        return .UnableToSetCookie
    default:
        return nil
    }
}

private func errorString(_ name: Swift.String, details: Swift.String? = nil) -> WTF.String {
    if let details {
        return WTF.String(fromUTF8: "\(name);\(details)")
    }
    return WTF.String(fromUTF8: name)
}

private func parseCookieSameSitePolicy(_ raw: Swift.String) -> Inspector.`Protocol`.Automation.CookieSameSitePolicy? {
    switch raw {
    case "None":
        return .None
    case "Lax":
        return .Lax
    case "Strict":
        return .Strict
    default:
        return nil
    }
}

private func parseKeyModifierBit(_ raw: Swift.String) -> UInt32? {
    switch raw {
    case "Alt":
        return UInt32(WebKit.WebEventModifier.AltKey.rawValue)
    case "Meta":
        return UInt32(WebKit.WebEventModifier.MetaKey.rawValue)
    case "Control":
        return UInt32(WebKit.WebEventModifier.ControlKey.rawValue)
    case "Shift":
        return UInt32(WebKit.WebEventModifier.ShiftKey.rawValue)
    case "CapsLock":
        return UInt32(WebKit.WebEventModifier.CapsLockKey.rawValue)
    default:
        return nil
    }
}

private func parseKeyboardInteractionType(_ raw: Swift.String) -> Inspector.`Protocol`.Automation.KeyboardInteractionType? {
    switch raw {
    case "KeyPress":
        return .KeyPress
    case "KeyRelease":
        return .KeyRelease
    case "InsertByKey":
        return .InsertByKey
    default:
        return nil
    }
}

private func parseMouseButton(_ raw: Swift.String) -> Inspector.`Protocol`.Automation.MouseButton? {
    switch raw {
    case "None":
        return .None
    case "Left":
        return .Left
    case "Middle":
        return .Middle
    case "Right":
        return .Right
    case "Back":
        return .Back
    case "Forward":
        return .Forward
    default:
        return nil
    }
}

private func parseMouseInteraction(_ raw: Swift.String) -> Inspector.`Protocol`.Automation.MouseInteraction? {
    switch raw {
    case "Move":
        return .Move
    case "Down":
        return .Down
    case "Up":
        return .Up
    case "SingleClick":
        return .SingleClick
    case "DoubleClick":
        return .DoubleClick
    default:
        return nil
    }
}

private func parseMouseMoveOrigin(_ raw: Swift.String) -> Inspector.`Protocol`.Automation.MouseMoveOrigin? {
    switch raw {
    case "Viewport":
        return .Viewport
    case "Pointer":
        return .Pointer
    case "Element":
        return .Element
    default:
        return nil
    }
}

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
private func parseInputSourceType(_ raw: Swift.String) -> WebKit.SimulatedInputSourceType? {
    switch raw {
    case "Null":
        return .Null
    case "Keyboard":
        return .Keyboard
    case "Mouse":
        return .Mouse
    case "Touch":
        return .Touch
    case "Wheel":
        return .Wheel
    case "Pen":
        return .Pen
    default:
        return nil
    }
}
#endif

private func parseVirtualKey(_ raw: Swift.String) -> Inspector.`Protocol`.Automation.VirtualKey? {
    switch raw {
    case "Shift": return .Shift
    case "ShiftRight": return .ShiftRight
    case "Control": return .Control
    case "ControlRight": return .ControlRight
    case "Alternate": return .Alternate
    case "AlternateRight": return .AlternateRight
    case "Meta": return .Meta
    case "MetaRight": return .MetaRight
    case "Command": return .Command
    case "CommandRight": return .CommandRight
    case "Cancel": return .Cancel
    case "Help": return .Help
    case "Backspace": return .Backspace
    case "Tab": return .Tab
    case "Clear": return .Clear
    case "Enter": return .Enter
    case "Pause": return .Pause
    case "Escape": return .Escape
    case "PageUp": return .PageUp
    case "PageUpRight": return .PageUpRight
    case "PageDown": return .PageDown
    case "PageDownRight": return .PageDownRight
    case "End": return .End
    case "EndRight": return .EndRight
    case "Home": return .Home
    case "HomeRight": return .HomeRight
    case "LeftArrow": return .LeftArrow
    case "LeftArrowRight": return .LeftArrowRight
    case "UpArrow": return .UpArrow
    case "UpArrowRight": return .UpArrowRight
    case "RightArrow": return .RightArrow
    case "RightArrowRight": return .RightArrowRight
    case "DownArrow": return .DownArrow
    case "DownArrowRight": return .DownArrowRight
    case "Insert": return .Insert
    case "InsertRight": return .InsertRight
    case "Delete": return .Delete
    case "DeleteRight": return .DeleteRight
    case "Space": return .Space
    case "Semicolon": return .Semicolon
    case "Equals": return .Equals
    case "Return": return .Return
    case "NumberPad0": return .NumberPad0
    case "NumberPad1": return .NumberPad1
    case "NumberPad2": return .NumberPad2
    case "NumberPad3": return .NumberPad3
    case "NumberPad4": return .NumberPad4
    case "NumberPad5": return .NumberPad5
    case "NumberPad6": return .NumberPad6
    case "NumberPad7": return .NumberPad7
    case "NumberPad8": return .NumberPad8
    case "NumberPad9": return .NumberPad9
    case "NumberPadMultiply": return .NumberPadMultiply
    case "NumberPadAdd": return .NumberPadAdd
    case "NumberPadSeparator": return .NumberPadSeparator
    case "NumberPadSubtract": return .NumberPadSubtract
    case "NumberPadDecimal": return .NumberPadDecimal
    case "NumberPadDivide": return .NumberPadDivide
    case "Function1": return .Function1
    case "Function2": return .Function2
    case "Function3": return .Function3
    case "Function4": return .Function4
    case "Function5": return .Function5
    case "Function6": return .Function6
    case "Function7": return .Function7
    case "Function8": return .Function8
    case "Function9": return .Function9
    case "Function10": return .Function10
    case "Function11": return .Function11
    case "Function12": return .Function12
    default:
        return nil
    }
}

private func clampFiniteFloatToInt32(_ value: Float) -> Int32 {
    guard value.isFinite else {
        return value.isNaN || value < 0 ? 0 : Int32.max
    }
    if value <= 0 {
        return 0
    }
    if value >= Float(Int32.max) {
        return Int32.max
    }
    return Int32(value)
}

// MARK: - Session State Table

private struct FrameKey: Hashable, Sendable {
    var processID: UInt64
    var objectID: UInt64
}

private struct NavigationKey: Equatable, Sendable {
    var processID: UInt64
    var objectID: UInt64
}

// Insertion-ordered string set with O(1) membership and FIFO eviction matching WTF::ListHashSet<String>.
private struct OrderedStringSet: Sendable {
    private var order: [Swift.String] = []
    private var members: Set<Swift.String> = []
    private var headIndex = 0

    var count: Int {
        members.count
    }

    var isEmpty: Bool {
        members.isEmpty
    }

    func contains(_ value: Swift.String) -> Bool {
        members.contains(value)
    }

    mutating func insert(_ value: Swift.String) {
        guard members.insert(value).inserted else {
            return
        }
        order.append(value)
    }

    mutating func removeFirst() {
        while headIndex < order.count {
            let candidate = order[headIndex]
            headIndex += 1
            if members.remove(candidate) != nil {
                break
            }
        }
        if headIndex > 1024 && headIndex * 2 >= order.count {
            order.removeFirst(headIndex)
            headIndex = 0
        }
    }

    var elements: [Swift.String] {
        var result: [Swift.String] = []
        result.reserveCapacity(members.count)
        for index in headIndex..<order.count where members.contains(order[index]) {
            result.append(order[index])
        }
        return result
    }
}

private struct PendingPageNavigationEntry: Sendable {
    var callbackID: UInt64
    var awaitedNavigation: NavigationKey?
    var awaitedSequenceNumber: UInt64?
    var isForSameDocumentNavigation: Bool
    var navigationWasDestroyed: Bool
}

private struct BidiPendingNavigationEntry: Sendable {
    var id: UInt64
    var pageID: UInt64?
    var frameKey: FrameKey
    var navigationID: NavigationKey?
    var failed: Bool
    var isFragmentNavigation: Bool
    var commitCallbackID: UInt64?
    var completionCallbackID: UInt64
    var requestedURL: Swift.String

    func matches(isMainFrame: Bool, pageID targetPageID: UInt64?, frameKey targetFrameKey: FrameKey) -> Bool {
        if let expectedPageID = pageID {
            return isMainFrame && targetPageID == expectedPageID
        }
        return frameKey == targetFrameKey
    }
}

private struct WebAutomationSessionState: Sendable {
    var webPageHandleMap: [UInt64: Swift.String] = [:]
    var handleWebPageMap: [Swift.String: UInt64] = [:]

    var webFrameHandleMap: [FrameKey: Swift.String] = [:]
    var handleWebFrameMap: [Swift.String: FrameKey] = [:]

    var knownNodeReferences: [FrameKey: OrderedStringSet] = [:]

    var pendingCloseCallbacksPerPage: [UInt64: [UInt64]] = [:]
    var pendingNormalNavCallbacksPerPage: [UInt64: [PendingPageNavigationEntry]] = [:]
    var pendingEagerNavCallbacksPerPage: [UInt64: [PendingPageNavigationEntry]] = [:]
    var pendingNormalNavCallbacksPerFrame: [FrameKey: [UInt64]] = [:]
    var pendingEagerNavCallbacksPerFrame: [FrameKey: [UInt64]] = [:]

    var pendingMouseFlushedCallbacksPerPage: [UInt64: UInt64] = [:]
    var pendingKeyboardFlushedCallbacksPerPage: [UInt64: UInt64] = [:]
    var pendingWheelFlushedCallbacksPerPage: [UInt64: UInt64] = [:]

    var evaluateJavaScriptCallbackIDs: [UInt64] = []
    var evaluateBidiScriptCallbackIDs: Set<UInt64> = []
    var evaluateBidiCallFunctionCallbackIDs: Set<UInt64> = []

    var nextBidiPendingNavigationID: UInt64 = 1
    var bidiPendingNavigations: [BidiPendingNavigationEntry] = []

    var filesToSelectForFileUpload: [Swift.String] = []
    var permissionForGetUserMedia = true
    var simulatingTouchInteraction = false

    var lastClickTimeSeconds = 0.0
    var lastClickPosition: (x: Int32, y: Int32)?
    var lastPosition: (x: Int32, y: Int32)?
    var clickCount: UInt32 = 1
    var mouseButtonsCurrentlyDown: [Int32: Bool] = [:]

    var hasPendingNavigationCallbacks: Bool {
        if bidiPendingNavigations.contains(where: { $0.commitCallbackID != nil }) {
            return true
        }
        return !pendingNormalNavCallbacksPerPage.isEmpty
            || !pendingEagerNavCallbacksPerPage.isEmpty
            || !pendingNormalNavCallbacksPerFrame.isEmpty
            || !pendingEagerNavCallbacksPerFrame.isEmpty
    }
}

private struct WebAutomationSessionStateTable: Sendable {
    var nextID: UInt64 = 1
    var states: [UInt64: WebAutomationSessionState] = [:]
}

private let sessionStateTable = Mutex(WebAutomationSessionStateTable())

// MARK: - State Lifecycle & Core Helpers

@_expose(Cxx)
@used
func createWebAutomationSessionState() -> UInt64 {
    sessionStateTable.withLock { table in
        let id = table.nextID
        table.nextID &+= 1
        table.states[id] = WebAutomationSessionState()
        return id
    }
}

@_expose(Cxx)
@used
func destroyWebAutomationSessionState(_ stateID: UInt64) {
    sessionStateTable.withLock { table in
        _ = table.states.removeValue(forKey: stateID)
    }
}

@_expose(Cxx)
@used
func swiftAutomationCommandErrorToProtocolString(
    _ type: Inspector.`Protocol`.Automation.ErrorMessage,
    _ hasMessage: Bool,
    _ message: consuming WTF.String
) -> WTF.String {
    let name = protocolErrorName(type)
    if !hasMessage {
        return WTF.String(fromUTF8: name)
    }
    return WTF.String(fromUTF8: "\(name);\(message.description)")
}

@_expose(Cxx)
@used
func swiftPageLoadTimeoutSeconds(_ hasTimeout: Bool, _ timeoutMilliseconds: Double) -> Double {
    guard hasTimeout else {
        return defaultPageLoadTimeoutSeconds
    }
    if timeoutMilliseconds >= maxSafeIntegerDouble {
        return Double.infinity
    }
    return timeoutMilliseconds / 1000.0
}

@_expose(Cxx)
@used
func swiftIsNavigableClosedError(_ error: consuming WTF.String) -> Bool {
    let errorText = error.description
    return errorText.hasPrefix("WindowNotFound") || errorText.hasPrefix("FrameNotFound")
}

@_expose(Cxx)
@used
func swiftNormalizedBidiScriptEvaluationError(
    _ errorType: consuming WTF.String,
    _ errorDetails: consuming WTF.String
) -> WTF.String {
    let parsed = parseProtocolErrorMessage(errorType.description)
    let isMissingBrowsingContext = parsed == .WindowNotFound || parsed == .FrameNotFound

    var details = errorDetails.description
    if details.isEmpty {
        details =
            isMissingBrowsingContext
            ? "The browsing context is no longer available."
            : "Script evaluation failed."
    }

    if isMissingBrowsingContext {
        return errorString("FrameNotFound", details: details)
    }
    return errorString("InternalError", details: details)
}

// MARK: - Page & Frame Handle Tracking

@_expose(Cxx)
@used
func swiftPageIDForHandle(_ stateID: UInt64, _ handle: consuming WTF.String) -> UInt64 {
    let key = handle.description
    return sessionStateTable.withLock { table in
        table.states[stateID]?.handleWebPageMap[key] ?? 0
    }
}

@_expose(Cxx)
@used
func swiftHandleForPageID(_ stateID: UInt64, _ pageID: UInt64) -> WTF.String {
    let existing: Swift.String? = sessionStateTable.withLock { table in
        table.states[stateID]?.webPageHandleMap[pageID]
    }
    if let existing {
        return WTF.String(fromUTF8: existing)
    }

    let uuid = WebKit.WebAutomationSession.createUppercaseUUIDString().description
    let newHandle = "page-\(uuid)"

    let storedHandle: Swift.String = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return newHandle
        }
        if let alreadyAdded = state.webPageHandleMap[pageID] {
            return alreadyAdded
        }
        state.webPageHandleMap[pageID] = newHandle
        state.handleWebPageMap[newHandle] = pageID
        table.states[stateID] = state
        return newHandle
    }
    return WTF.String(fromUTF8: storedHandle)
}

@_expose(Cxx)
@used
func swiftExistingHandleForPageID(_ stateID: UInt64, _ pageID: UInt64) -> WTF.String {
    let existing: Swift.String? = sessionStateTable.withLock { table in
        table.states[stateID]?.webPageHandleMap[pageID]
    }
    if let existing {
        return WTF.String(fromUTF8: existing)
    }
    return WTF.String()
}

@_expose(Cxx)
@used
func swiftRemovePageHandle(_ stateID: UInt64, _ pageID: UInt64, _ handle: consuming WTF.String) {
    let key = handle.description
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        state.handleWebPageMap.removeValue(forKey: key)
        state.webPageHandleMap.removeValue(forKey: pageID)
        table.states[stateID] = state
    }
}

@_expose(Cxx)
@used
func swiftHandleForFrameID(_ stateID: UInt64, _ processID: UInt64, _ objectID: UInt64) -> WTF.String {
    let frameKey = FrameKey(processID: processID, objectID: objectID)
    let existing: Swift.String? = sessionStateTable.withLock { table in
        table.states[stateID]?.webFrameHandleMap[frameKey]
    }
    if let existing {
        return WTF.String(fromUTF8: existing)
    }

    let uuid = WebKit.WebAutomationSession.createUppercaseUUIDString().description
    let newHandle = "frame-\(uuid)"

    let storedHandle: Swift.String = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return newHandle
        }
        if let alreadyAdded = state.webFrameHandleMap[frameKey] {
            return alreadyAdded
        }
        state.webFrameHandleMap[frameKey] = newHandle
        state.handleWebFrameMap[newHandle] = frameKey
        table.states[stateID] = state
        return newHandle
    }
    return WTF.String(fromUTF8: storedHandle)
}

@_expose(Cxx)
struct SwiftUInt64List {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    private var values: [UInt64] = []

    init(_ values: [UInt64] = []) {
        self.values = values
    }

    @used
    func getCount() -> Int { values.count }
    @used
    func valueAt(_ index: Int) -> UInt64 { values[index] }
    @used
    mutating func append(_ value: UInt64) { values.append(value) }
}

@_expose(Cxx)
struct SwiftFrameLookupResult {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var found: Bool = false
    fileprivate var processID: UInt64 = 0
    fileprivate var objectID: UInt64 = 0

    @used
    func getFound() -> Bool { found }
    @used
    func getProcessID() -> UInt64 { processID }
    @used
    func getObjectID() -> UInt64 { objectID }
}

@_expose(Cxx)
struct SwiftNodeHandleResult {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var isInvalidValue: Bool = false
    fileprivate var value: WTF.String = WTF.String()

    fileprivate init(isInvalid: Bool = false, value: consuming WTF.String = WTF.String()) {
        self.isInvalidValue = isInvalid
        self.value = value
    }

    @used
    func isInvalid() -> Bool { isInvalidValue }
    @used
    func getValue() -> WTF.String { value }
}

@available(*, unavailable)
extension SwiftNodeHandleResult: Sendable {}

@_expose(Cxx)
struct SwiftParsedWindowFrameParams {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var hasOriginValue: Bool = false
    fileprivate var x: Double = 0
    fileprivate var y: Double = 0
    fileprivate var hasSizeValue: Bool = false
    fileprivate var width: Double = 0
    fileprivate var height: Double = 0
    fileprivate var error: WTF.String = WTF.String()

    @used
    func hasOrigin() -> Bool { hasOriginValue }
    @used
    func getX() -> Double { x }
    @used
    func getY() -> Double { y }
    @used
    func hasSize() -> Bool { hasSizeValue }
    @used
    func getWidth() -> Double { width }
    @used
    func getHeight() -> Double { height }
    @used
    func getError() -> WTF.String { error }
}

@available(*, unavailable)
extension SwiftParsedWindowFrameParams: Sendable {}

@_expose(Cxx)
struct SwiftParsedCookieParams {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var name: WTF.String = WTF.String()
    fileprivate var value: WTF.String = WTF.String()
    fileprivate var domain: WTF.String = WTF.String()
    fileprivate var path: WTF.String = WTF.String()
    fileprivate var expires: Double = 0
    fileprivate var secure: Bool = false
    fileprivate var session: Bool = false
    fileprivate var httpOnly: Bool = false
    fileprivate var sameSite: Inspector.`Protocol`.Automation.CookieSameSitePolicy = .None
    fileprivate var error: WTF.String = WTF.String()

    @used
    func getName() -> WTF.String { name }
    @used
    func getValue() -> WTF.String { value }
    @used
    func getDomain() -> WTF.String { domain }
    @used
    func getPath() -> WTF.String { path }
    @used
    func getExpires() -> Double { expires }
    @used
    func getSecure() -> Bool { secure }
    @used
    func getSession() -> Bool { session }
    @used
    func getHttpOnly() -> Bool { httpOnly }
    @used
    func getSameSite() -> Inspector.`Protocol`.Automation.CookieSameSitePolicy { sameSite }
    @used
    func getError() -> WTF.String { error }
}

@available(*, unavailable)
extension SwiftParsedCookieParams: Sendable {}

@_expose(Cxx)
struct SwiftOpenPanelSelection {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var shouldCancel: Bool = true
    private var files: [WTF.String] = []

    fileprivate init(shouldCancel: Bool = true, files: [WTF.String] = []) {
        self.shouldCancel = shouldCancel
        self.files = files
    }

    @used
    func getShouldCancel() -> Bool { shouldCancel }
    @used
    func getFileCount() -> Int { files.count }
    @used
    func fileAt(_ index: Int) -> WTF.String { files[index] }
}

@available(*, unavailable)
extension SwiftOpenPanelSelection: Sendable {}

@_expose(Cxx)
struct SwiftParsedMouseParams {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var x: Float = 0
    fileprivate var y: Float = 0
    fileprivate var modifiers: UInt32 = 0
    fileprivate var error: WTF.String = WTF.String()

    @used
    func getX() -> Float { x }
    @used
    func getY() -> Float { y }
    @used
    func getModifiers() -> UInt32 { modifiers }
    @used
    func getError() -> WTF.String { error }
}

@available(*, unavailable)
extension SwiftParsedMouseParams: Sendable {}

@_expose(Cxx)
struct SwiftClampedMouseCoordinates {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var clampedFloatX: Float = 0
    fileprivate var clampedFloatY: Float = 0
    fileprivate var intX: Int32 = 0
    fileprivate var intY: Int32 = 0

    @used
    func getClampedFloatX() -> Float { clampedFloatX }
    @used
    func getClampedFloatY() -> Float { clampedFloatY }
    @used
    func getIntX() -> Int32 { intX }
    @used
    func getIntY() -> Int32 { intY }
}

@_expose(Cxx)
struct SwiftParsedKeyboardAction {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var isVirtualKeyValue: Bool = false
    fileprivate var type: Inspector.`Protocol`.Automation.KeyboardInteractionType = .InsertByKey
    fileprivate var virtualKey: Inspector.`Protocol`.Automation.VirtualKey = .Shift
    fileprivate var text: WTF.String = WTF.String()

    @used
    func isVirtualKey() -> Bool { isVirtualKeyValue }
    @used
    func getType() -> Inspector.`Protocol`.Automation.KeyboardInteractionType { type }
    @used
    func getVirtualKey() -> Inspector.`Protocol`.Automation.VirtualKey { virtualKey }
    @used
    func getText() -> WTF.String { text }
}

@available(*, unavailable)
extension SwiftParsedKeyboardAction: Sendable {}

@_expose(Cxx)
struct SwiftParsedKeyboardInteractions {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var actions: [SwiftParsedKeyboardAction] = []
    fileprivate var error: WTF.String = WTF.String()

    @used
    func getError() -> WTF.String { error }
    @used
    func getActionCount() -> Int { actions.count }
    @used
    func actionAt(_ index: Int) -> SwiftParsedKeyboardAction { actions[index] }
}

@available(*, unavailable)
extension SwiftParsedKeyboardInteractions: Sendable {}

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
@_expose(Cxx)
struct SwiftParsedInteractionSource {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var sourceId: WTF.String = WTF.String()
    fileprivate var type: WebKit.SimulatedInputSourceType = .Null

    @used
    func getSourceId() -> WTF.String { sourceId }
    @used
    func getType() -> WebKit.SimulatedInputSourceType { type }
}

@available(*, unavailable)
extension SwiftParsedInteractionSource: Sendable {}

@_expose(Cxx)
struct SwiftParsedStepState {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var sourceId: WTF.String = WTF.String()
    fileprivate var pressedCharKeys: [WTF.String] = []
    fileprivate var pressedVirtualKeys: [Inspector.`Protocol`.Automation.VirtualKey] = []
    fileprivate var hasPressedButtonValue: Bool = false
    fileprivate var pressedButton: Inspector.`Protocol`.Automation.MouseButton = .None
    fileprivate var hasMouseInteractionValue: Bool = false
    fileprivate var mouseInteraction: Inspector.`Protocol`.Automation.MouseInteraction = .Move
    fileprivate var hasOriginValue: Bool = false
    fileprivate var origin: Inspector.`Protocol`.Automation.MouseMoveOrigin = .Viewport
    fileprivate var nodeHandle: WTF.String = WTF.String()
    fileprivate var hasLocationValue: Bool = false
    fileprivate var locationX: Int32 = 0
    fileprivate var locationY: Int32 = 0
    fileprivate var hasScrollDeltaValue: Bool = false
    fileprivate var scrollDeltaWidth: Int32 = 0
    fileprivate var scrollDeltaHeight: Int32 = 0
    fileprivate var hasDurationValue: Bool = false
    fileprivate var durationMilliseconds: Double = 0

    @used
    func getSourceId() -> WTF.String { sourceId }
    @used
    func getPressedCharKeyCount() -> Int { pressedCharKeys.count }
    @used
    func pressedCharKeyAt(_ index: Int) -> WTF.String { pressedCharKeys[index] }
    @used
    func getPressedVirtualKeyCount() -> Int { pressedVirtualKeys.count }
    @used
    func pressedVirtualKeyAt(_ index: Int) -> Inspector.`Protocol`.Automation.VirtualKey { pressedVirtualKeys[index] }
    @used
    func hasPressedButton() -> Bool { hasPressedButtonValue }
    @used
    func getPressedButton() -> Inspector.`Protocol`.Automation.MouseButton { pressedButton }
    @used
    func hasMouseInteraction() -> Bool { hasMouseInteractionValue }
    @used
    func getMouseInteraction() -> Inspector.`Protocol`.Automation.MouseInteraction { mouseInteraction }
    @used
    func hasOrigin() -> Bool { hasOriginValue }
    @used
    func getOrigin() -> Inspector.`Protocol`.Automation.MouseMoveOrigin { origin }
    @used
    func getNodeHandle() -> WTF.String { nodeHandle }
    @used
    func hasLocation() -> Bool { hasLocationValue }
    @used
    func getLocationX() -> Int32 { locationX }
    @used
    func getLocationY() -> Int32 { locationY }
    @used
    func hasScrollDelta() -> Bool { hasScrollDeltaValue }
    @used
    func getScrollDeltaWidth() -> Int32 { scrollDeltaWidth }
    @used
    func getScrollDeltaHeight() -> Int32 { scrollDeltaHeight }
    @used
    func hasDuration() -> Bool { hasDurationValue }
    @used
    func getDurationMilliseconds() -> Double { durationMilliseconds }
}

@available(*, unavailable)
extension SwiftParsedStepState: Sendable {}

@_expose(Cxx)
struct SwiftParsedInteractionStep {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var states: [SwiftParsedStepState] = []

    @used
    func getStateCount() -> Int { states.count }
    @used
    func stateAt(_ index: Int) -> SwiftParsedStepState { states[index] }
}

@available(*, unavailable)
extension SwiftParsedInteractionStep: Sendable {}

@_expose(Cxx)
struct SwiftParsedInteractionSequence {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var sources: [SwiftParsedInteractionSource] = []
    fileprivate var steps: [SwiftParsedInteractionStep] = []
    fileprivate var error: WTF.String = WTF.String()

    @used
    func getError() -> WTF.String { error }
    @used
    func getSourceCount() -> Int { sources.count }
    @used
    func sourceAt(_ index: Int) -> SwiftParsedInteractionSource { sources[index] }
    @used
    func getStepCount() -> Int { steps.count }
    @used
    func stepAt(_ index: Int) -> SwiftParsedInteractionStep { steps[index] }
}

@available(*, unavailable)
extension SwiftParsedInteractionSequence: Sendable {}
#endif

@_expose(Cxx)
@used
func swiftFrameIDForHandle(
    _ stateID: UInt64,
    _ handle: consuming WTF.String
) -> SwiftFrameLookupResult {
    let key = handle.description
    let found: FrameKey? = sessionStateTable.withLock { table in
        table.states[stateID]?.handleWebFrameMap[key]
    }
    guard let found else {
        return SwiftFrameLookupResult()
    }
    return SwiftFrameLookupResult(found: true, processID: found.processID, objectID: found.objectID)
}

@_expose(Cxx)
@used
func swiftAllTrackedFrameKeys(_ stateID: UInt64) -> SwiftUInt64List {
    let keys: [FrameKey] = sessionStateTable.withLock { table in
        guard let state = table.states[stateID] else {
            return []
        }
        return Array(state.webFrameHandleMap.keys)
    }
    var values: [UInt64] = []
    values.reserveCapacity(keys.count * 2)
    for key in keys {
        values.append(key.processID)
        values.append(key.objectID)
    }
    return SwiftUInt64List(values)
}

@_expose(Cxx)
@used
func swiftAddKnownNodeReference(
    _ stateID: UInt64,
    _ processID: UInt64,
    _ objectID: UInt64,
    _ nodeHandle: consuming WTF.String
) {
    let frameKey = FrameKey(processID: processID, objectID: objectID)
    let handleString = nodeHandle.description
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        var references = state.knownNodeReferences[frameKey] ?? OrderedStringSet()
        references.insert(handleString)
        if references.count > maxKnownNodeReferencesPerFrame {
            references.removeFirst()
        }
        state.knownNodeReferences[frameKey] = references
        table.states[stateID] = state
    }
}

@_expose(Cxx)
@used
func swiftIsKnownNodeReference(
    _ stateID: UInt64,
    _ processID: UInt64,
    _ objectID: UInt64,
    _ nodeHandle: consuming WTF.String
) -> Bool {
    let frameKey = FrameKey(processID: processID, objectID: objectID)
    let handleString = nodeHandle.description
    return sessionStateTable.withLock { table in
        table.states[stateID]?.knownNodeReferences[frameKey]?.contains(handleString) ?? false
    }
}

// MARK: - Shared Reference & JSON Parameter Parsing

@_expose(Cxx)
@used
func swiftNodeHandleForSharedReference(
    _ sharedReference: WTF.JSONImpl.Object
) -> SwiftNodeHandleResult {
    // https://w3c.github.io/webdriver-bidi/#type-script-SharedReference
    guard let sharedID = sharedReference.getValue(WTF.String(fromUTF8: "sharedId")).get(),
        sharedID.type() == .String
    else {
        return SwiftNodeHandleResult(isInvalid: true, value: WTF.String(fromUTF8: "The 'sharedId' parameter must be a string"))
    }

    if let handle = sharedReference.getValue(WTF.String(fromUTF8: "handle")).get(),
        handle.type() != .String
    {
        return SwiftNodeHandleResult(isInvalid: true, value: WTF.String(fromUTF8: "The 'handle' parameter must be a string"))
    }

    var result = WTF.String()
    _ = sharedID.asString(&result)
    return SwiftNodeHandleResult(isInvalid: false, value: result)
}

@_expose(Cxx)
@used
func swiftParseWindowFrameParams(
    _ origin: WTF.JSONImpl.Object?,
    _ size: WTF.JSONImpl.Object?
) -> SwiftParsedWindowFrameParams {
    var result = SwiftParsedWindowFrameParams()

    if let origin {
        guard let x = Optional(fromCxx: origin.getDouble(WTF.String(fromUTF8: "x"))) else {
            result.error = errorString("MissingParameter", details: "The 'x' parameter was not found or invalid.")
            return result
        }
        guard let y = Optional(fromCxx: origin.getDouble(WTF.String(fromUTF8: "y"))) else {
            result.error = errorString("MissingParameter", details: "The 'y' parameter was not found or invalid.")
            return result
        }
        result.hasOriginValue = true
        result.x = x
        result.y = y
    }

    if let size {
        guard let width = Optional(fromCxx: size.getDouble(WTF.String(fromUTF8: "width"))) else {
            result.error = errorString("MissingParameter", details: "The 'width' parameter was not found or invalid.")
            return result
        }
        if width < 0 {
            result.error = errorString("InvalidParameter", details: "The 'width' parameter had an invalid value.")
            return result
        }
        guard let height = Optional(fromCxx: size.getDouble(WTF.String(fromUTF8: "height"))) else {
            result.error = errorString("MissingParameter", details: "The 'height' parameter was not found or invalid.")
            return result
        }
        if height < 0 {
            result.error = errorString("InvalidParameter", details: "The 'height' parameter had an invalid value.")
            return result
        }
        result.hasSizeValue = true
        result.width = width
        result.height = height
    }

    return result
}

@_expose(Cxx)
@used
func swiftDomainByAddingDotPrefixIfNeeded(_ domain: consuming WTF.String) -> WTF.String {
    let text = domain.description
    if !text.hasPrefix(".") {
        // RFC 2965: If an explicitly specified value does not start with a dot, the user agent supplies a leading dot.
        // Assume that any host that ends with a digit is trying to be an IP address.
        if !WebKit.WebAutomationSession.hostIsIPAddress(domain) {
            return WTF.String(fromUTF8: ".\(text)")
        }
    }
    return domain
}

@_expose(Cxx)
@used
func swiftParseAddSingleCookie(
    _ cookieObject: WTF.JSONImpl.Object,
    _ activeURLHost: consuming WTF.String
) -> SwiftParsedCookieParams {
    var result = SwiftParsedCookieParams()

    let name = cookieObject.getString(WTF.String(fromUTF8: "name"))
    if name.isNull() {
        result.error = errorString("MissingParameter", details: "The parameter 'name' was not found.")
        return result
    }
    result.name = name

    let value = cookieObject.getString(WTF.String(fromUTF8: "value"))
    if value.isNull() {
        result.error = errorString("MissingParameter", details: "The parameter 'value' was not found.")
        return result
    }
    result.value = value

    let domain = cookieObject.getString(WTF.String(fromUTF8: "domain"))
    if domain.isNull() {
        result.error = errorString("MissingParameter", details: "The parameter 'domain' was not found.")
        return result
    }
    if domain.isEmpty() {
        result.domain = activeURLHost
    } else {
        result.domain = swiftDomainByAddingDotPrefixIfNeeded(domain)
    }

    let path = cookieObject.getString(WTF.String(fromUTF8: "path"))
    if path.isNull() {
        result.error = errorString("MissingParameter", details: "The parameter 'path' was not found.")
        return result
    }
    result.path = path

    guard let expires = Optional(fromCxx: cookieObject.getDouble(WTF.String(fromUTF8: "expires"))) else {
        result.error = errorString("MissingParameter", details: "The parameter 'expires' was not found.")
        return result
    }
    result.expires = expires * 1000.0

    guard let secure = Optional(fromCxx: cookieObject.getBoolean(WTF.String(fromUTF8: "secure"))) else {
        result.error = errorString("MissingParameter", details: "The parameter 'secure' was not found.")
        return result
    }
    result.secure = secure

    guard let session = Optional(fromCxx: cookieObject.getBoolean(WTF.String(fromUTF8: "session"))) else {
        result.error = errorString("MissingParameter", details: "The parameter 'session' was not found.")
        return result
    }
    result.session = session

    guard let httpOnly = Optional(fromCxx: cookieObject.getBoolean(WTF.String(fromUTF8: "httpOnly"))) else {
        result.error = errorString("MissingParameter", details: "The parameter 'httpOnly' was not found.")
        return result
    }
    result.httpOnly = httpOnly

    let sameSite = cookieObject.getString(WTF.String(fromUTF8: "sameSite"))
    if sameSite.isNull() {
        result.error = errorString("MissingParameter", details: "The parameter 'sameSite' was not found.")
        return result
    }
    guard let parsedSameSite = parseCookieSameSitePolicy(sameSite.description) else {
        result.error = errorString("InvalidParameter", details: "The parameter 'sameSite' has an unknown value.")
        return result
    }
    result.sameSite = parsedSameSite

    return result
}

@_expose(Cxx)
@used
func swiftShouldAllowGetUserMedia(_ stateID: UInt64) -> Bool {
    sessionStateTable.withLock { table in
        table.states[stateID]?.permissionForGetUserMedia ?? true
    }
}

@_expose(Cxx)
@used
func swiftSetSessionPermissions(_ stateID: UInt64, _ permissions: WTF.JSONImpl.Array) -> WTF.String {
    let arrayBase = jsonArrayBase(permissions)
    var updatedGetUserMedia: Bool?

    for index in 0..<arrayBase.length() {
        let value = arrayBase.get(index).get()
        guard let permission = value.asObject().get() else {
            return errorString("InvalidParameter", details: "The parameter 'permissions' is invalid.")
        }

        let permissionName = permission.getString(WTF.String(fromUTF8: "permission"))
        if permissionName.isNull() {
            return errorString("InvalidParameter", details: "The parameter 'permission' is missing or invalid.")
        }
        guard permissionName.description == "GetUserMedia" else {
            return errorString("InvalidParameter", details: "The parameter 'permission' has an unknown value.")
        }

        guard let permissionValue = Optional(fromCxx: permission.getBoolean(WTF.String(fromUTF8: "value"))) else {
            return errorString("InvalidParameter", details: "The parameter 'value' is missing or invalid.")
        }

        updatedGetUserMedia = permissionValue
    }

    if let updatedGetUserMedia {
        sessionStateTable.withLock { table in
            table.states[stateID]?.permissionForGetUserMedia = updatedGetUserMedia
        }
    }
    return WTF.String()
}

// MARK: - File Upload Logic

private func fileCanBeAcceptedForUpload(
    _ filename: Swift.String,
    allowedMIMETypes: Set<Swift.String>,
    allowedFileExtensions: Set<Swift.String>
) -> Bool {
    if !WebKit.WebAutomationSession.fileExistsAtPath(WTF.String(fromUTF8: filename)) {
        return false
    }

    if allowedMIMETypes.isEmpty && allowedFileExtensions.isEmpty {
        return true
    }

    // We can't infer a MIME type from a file without an extension, just give up.
    guard let dotIndex = filename.lastIndex(of: ".") else {
        return false
    }
    let afterDot = filename.index(after: dotIndex)
    let extensionString = Swift.String(filename[afterDot...]).lowercased()
    if extensionString.isEmpty {
        return false
    }

    if allowedFileExtensions.contains(extensionString) {
        return true
    }

    let mappedMIMEType = WebKit.WebAutomationSession.mimeTypeForFileExtension(WTF.String(fromUTF8: extensionString))
        .description.lowercased()
    if mappedMIMEType.isEmpty {
        return false
    }

    if allowedMIMETypes.contains(mappedMIMEType) {
        return true
    }

    // Fall back to checking for a MIME type wildcard if an exact match is not found.
    let components = mappedMIMEType.split(separator: "/", omittingEmptySubsequences: false)
    if components.count != 2 {
        return false
    }

    let wildcardedMIMEType = "\(components[0])/*"
    return allowedMIMETypes.contains(wildcardedMIMEType)
}

@_expose(Cxx)
@used
func swiftSetFilesToSelectForFileUpload(
    _ stateID: UInt64,
    _ files: consuming WebKit.WebAutomationSession.StringVector
) {
    var swiftFiles: [Swift.String] = []
    swiftFiles.reserveCapacity(Int(files.size()))
    for index in 0..<files.size() {
        swiftFiles.append(files[index].description)
    }
    sessionStateTable.withLock { table in
        table.states[stateID]?.filesToSelectForFileUpload = swiftFiles
    }
}

@_expose(Cxx)
@used
func swiftEvaluateOpenPanelSelection(
    _ stateID: UInt64,
    _ allowMultipleFiles: Bool,
    _ allowedMIMETypesVector: consuming WebKit.WebAutomationSession.StringVector,
    _ allowedFileExtensionsVector: consuming WebKit.WebAutomationSession.StringVector
) -> SwiftOpenPanelSelection {
    let filesToSelect: [Swift.String] = sessionStateTable.withLock { table in
        table.states[stateID]?.filesToSelectForFileUpload ?? []
    }

    if filesToSelect.isEmpty || (filesToSelect.count > 1 && !allowMultipleFiles) {
        return SwiftOpenPanelSelection(shouldCancel: true)
    }

    var allowedMIMETypes: Set<Swift.String> = []
    for index in 0..<allowedMIMETypesVector.size() {
        allowedMIMETypes.insert(allowedMIMETypesVector[index].description)
    }

    var allowedFileExtensions: Set<Swift.String> = []
    for index in 0..<allowedFileExtensionsVector.size() {
        let ext = allowedFileExtensionsVector[index].description
        // WebCore vends extensions with leading periods. Strip these to simplify matching later.
        if ext.hasPrefix(".") {
            allowedFileExtensions.insert(Swift.String(ext.dropFirst()))
        } else {
            allowedFileExtensions.insert(ext)
        }
    }

    // Per §14.3.10.5 in the W3C spec, if at least one file cannot be accepted, the command should fail.
    for filename in filesToSelect
    where !fileCanBeAcceptedForUpload(
        filename,
        allowedMIMETypes: allowedMIMETypes,
        allowedFileExtensions: allowedFileExtensions
    ) {
        return SwiftOpenPanelSelection(shouldCancel: true)
    }

    return SwiftOpenPanelSelection(shouldCancel: false, files: filesToSelect.map { WTF.String(fromUTF8: $0) })
}

// MARK: - Mouse, Keyboard & Interaction Sequence Parsing

@_expose(Cxx)
@used
func swiftParseMouseInteractionParams(
    _ requestedPosition: WTF.JSONImpl.Object,
    _ keyModifierStrings: WTF.JSONImpl.Array
) -> SwiftParsedMouseParams {
    var result = SwiftParsedMouseParams()

    guard let x = Optional(fromCxx: requestedPosition.getDouble(WTF.String(fromUTF8: "x"))) else {
        result.error = errorString("MissingParameter", details: "The parameter 'x' was not found.")
        return result
    }
    result.x = Float(x)

    guard let y = Optional(fromCxx: requestedPosition.getDouble(WTF.String(fromUTF8: "y"))) else {
        result.error = errorString("MissingParameter", details: "The parameter 'y' was not found.")
        return result
    }
    result.y = Float(y)

    var modifiers: UInt32 = 0
    let arrayBase = jsonArrayBase(keyModifierStrings)
    for index in 0..<arrayBase.length() {
        let value = arrayBase.get(index).get()
        var modifierString = WTF.String()
        if !value.asString(&modifierString) || modifierString.isNull() {
            result.error = errorString("InvalidParameter", details: "The parameter 'modifiers' is invalid.")
            return result
        }
        guard let modifierBit = parseKeyModifierBit(modifierString.description) else {
            result.error = errorString("InvalidParameter", details: "A modifier in the 'modifiers' array is invalid.")
            return result
        }
        modifiers |= modifierBit
    }

    result.modifiers = modifiers
    return result
}

@_expose(Cxx)
@used
func swiftClampMouseCoordinates(
    _ floatX: Float,
    _ floatY: Float,
    _ windowWidth: Float,
    _ windowHeight: Float
) -> SwiftClampedMouseCoordinates {
    let clampedX = min(max(Float(0.0), floatX), windowWidth)
    let clampedY = min(max(Float(0.0), floatY), windowHeight)
    return SwiftClampedMouseCoordinates(
        clampedFloatX: clampedX,
        clampedFloatY: clampedY,
        intX: clampFiniteFloatToInt32(clampedX),
        intY: clampFiniteFloatToInt32(clampedY)
    )
}

@_expose(Cxx)
@used
func swiftParseKeyboardInteractions(
    _ interactions: WTF.JSONImpl.Array
) -> SwiftParsedKeyboardInteractions {
    var result = SwiftParsedKeyboardInteractions()
    let arrayBase = jsonArrayBase(interactions)
    if arrayBase.length() == 0 {
        result.error = errorString("InvalidParameter", details: "The parameter 'interactions' was not found or empty.")
        return result
    }

    for index in 0..<arrayBase.length() {
        let interactionValue = arrayBase.get(index).get()
        guard let interactionObject = interactionValue.asObject().get() else {
            result.error = errorString("InvalidParameter", details: "An interaction in the 'interactions' parameter was invalid.")
            return result
        }

        let typeString = interactionObject.getString(WTF.String(fromUTF8: "type"))
        if typeString.isNull() {
            result.error = errorString(
                "InvalidParameter",
                details: "An interaction in the 'interactions' parameter is missing the 'type' key."
            )
            return result
        }
        guard let interactionType = parseKeyboardInteractionType(typeString.description) else {
            result.error = errorString(
                "InvalidParameter",
                details: "An interaction in the 'interactions' parameter has an invalid 'type' key."
            )
            return result
        }

        let virtualKeyString = interactionObject.getString(WTF.String(fromUTF8: "key"))
        if !virtualKeyString.isNull() {
            guard let virtualKey = parseVirtualKey(virtualKeyString.description) else {
                result.error = errorString(
                    "InvalidParameter",
                    details: "An interaction in the 'interactions' parameter has an invalid 'key' value."
                )
                return result
            }
            var action = SwiftParsedKeyboardAction()
            action.isVirtualKeyValue = true
            action.type = interactionType
            action.virtualKey = virtualKey
            result.actions.append(action)
        }

        let keySequence = interactionObject.getString(WTF.String(fromUTF8: "text"))
        if !keySequence.isNull() {
            switch interactionType {
            case .KeyPress, .KeyRelease:
                result.error = errorString(
                    "InvalidParameter",
                    details: "An interaction in the 'interactions' parameter has an invalid 'key' value."
                )
                return result
            case .InsertByKey:
                var action = SwiftParsedKeyboardAction()
                action.isVirtualKeyValue = false
                action.type = interactionType
                action.text = keySequence
                result.actions.append(action)
            @unknown default:
                result.error = errorString(
                    "InvalidParameter",
                    details: "An interaction in the 'interactions' parameter has an invalid 'type' key."
                )
                return result
            }
        }

        if virtualKeyString.isNull() && keySequence.isNull() {
            result.error = errorString(
                "MissingParameter",
                details: "An interaction in the 'interactions' parameter is missing both 'key' and 'text'. One must be provided."
            )
            return result
        }
    }

    if result.actions.isEmpty {
        result.error = errorString("InternalError", details: "No actions to perform.")
    }
    return result
}

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
@_expose(Cxx)
@used
func swiftParseInteractionSequence(
    _ inputSources: WTF.JSONImpl.Array,
    _ steps: WTF.JSONImpl.Array,
    _ existingSourceIDs: consuming WebKit.WebAutomationSession.StringVector
) -> SwiftParsedInteractionSequence {
    var result = SwiftParsedInteractionSequence()

    let sourcesBase = jsonArrayBase(inputSources)
    if sourcesBase.length() == 0 {
        result.error = errorString("InvalidParameter", details: "The parameter 'inputSources' was not found or empty.")
        return result
    }

    var knownSourceIDs: Set<Swift.String> = []
    for index in 0..<existingSourceIDs.size() {
        knownSourceIDs.insert(existingSourceIDs[index].description)
    }

    var requestSourceIDs: Set<Swift.String> = []
    for index in 0..<sourcesBase.length() {
        guard let sourceValue = sourcesBase.get(index).get(),
            let sourceObject = sourceValue.asObject().get()
        else {
            result.error = errorString(
                "InvalidParameter",
                details: "An input source in the 'inputSources' parameter was invalid."
            )
            return result
        }

        let sourceID = sourceObject.getString(WTF.String(fromUTF8: "sourceId"))
        if sourceID.isNull() {
            result.error = errorString(
                "InvalidParameter",
                details: "An input source in the 'inputSources' parameter is missing a 'sourceId'."
            )
            return result
        }

        let sourceTypeString = sourceObject.getString(WTF.String(fromUTF8: "sourceType"))
        if sourceTypeString.isNull() {
            result.error = errorString(
                "InvalidParameter",
                details: "An input source in the 'inputSources' parameter is missing a 'sourceType'."
            )
            return result
        }

        guard var inputSourceType = parseInputSourceType(sourceTypeString.description) else {
            result.error = errorString(
                "InvalidParameter",
                details: "An input source in the 'inputSources' parameter has an invalid 'sourceType'."
            )
            return result
        }

        #if !ENABLE_WEBDRIVER_MOUSE_INTERACTIONS && ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
        if inputSourceType == .Mouse || inputSourceType == .Pen {
            inputSourceType = .Touch
        }
        #elseif ENABLE_WEBDRIVER_MOUSE_INTERACTIONS && !ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
        if inputSourceType == .Touch {
            inputSourceType = .Mouse
        }
        #endif

        #if !ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
        if inputSourceType == .Mouse {
            result.error = errorString("NotImplemented", details: "Mouse input sources are not yet supported.")
            return result
        }
        if inputSourceType == .Pen {
            result.error = errorString("NotImplemented", details: "Pen input sources are not yet supported.")
            return result
        }
        #endif
        #if !ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
        if inputSourceType == .Touch {
            result.error = errorString("NotImplemented", details: "Touch input sources are not yet supported.")
            return result
        }
        #endif
        #if !ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS
        if inputSourceType == .Keyboard {
            result.error = errorString("NotImplemented", details: "Keyboard input sources are not yet supported.")
            return result
        }
        #endif
        #if !ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
        if inputSourceType == .Wheel {
            result.error = errorString("NotImplemented", details: "Wheel input sources are not yet supported.")
            return result
        }
        #endif

        let sourceIDString = sourceID.description
        if !requestSourceIDs.insert(sourceIDString).inserted {
            result.error = errorString("InvalidParameter", details: "Two input sources with the same sourceId were specified.")
            return result
        }
        knownSourceIDs.insert(sourceIDString)

        var parsedSource = SwiftParsedInteractionSource()
        parsedSource.sourceId = sourceID
        parsedSource.type = inputSourceType
        result.sources.append(parsedSource)
    }

    let stepsBase = jsonArrayBase(steps)
    if stepsBase.length() == 0 {
        result.error = errorString("InvalidParameter", details: "The parameter 'steps' was not found or empty.")
        return result
    }

    for stepIndex in 0..<stepsBase.length() {
        guard let stepValue = stepsBase.get(stepIndex).get(),
            let stepObject = stepValue.asObject().get()
        else {
            result.error = errorString("InvalidParameter", details: "A step in the 'steps' parameter was not an object.")
            return result
        }

        guard let stepStates = stepObject.getArray(WTF.String(fromUTF8: "states")).get() else {
            result.error = errorString("InvalidParameter", details: "A step is missing the 'states' property.")
            return result
        }

        var parsedStep = SwiftParsedInteractionStep()
        let statesBase = jsonArrayBase(stepStates)
        for stateIndex in 0..<statesBase.length() {
            guard let stateValue = statesBase.get(stateIndex).get(),
                let stateObject = stateValue.asObject().get()
            else {
                result.error = errorString("InvalidParameter", details: "Encountered a non-object step state.")
                return result
            }

            let sourceID = stateObject.getString(WTF.String(fromUTF8: "sourceId"))
            if sourceID.isNull() {
                result.error = errorString("InvalidParameter", details: "Step state lacks required 'sourceId' property.")
                return result
            }

            if !knownSourceIDs.contains(sourceID.description) {
                result.error = errorString("InvalidParameter", details: "Unknown 'sourceId' specified.")
                return result
            }

            var parsedState = SwiftParsedStepState()
            parsedState.sourceId = sourceID

            // 'pressedCharKey' is the deprecated singular form of 'pressedCharKeys'; prefer the plural
            // form when a client sends both.
            if let pressedCharKeysArray = stateObject.getArray(WTF.String(fromUTF8: "pressedCharKeys")).get() {
                let charKeysBase = jsonArrayBase(pressedCharKeysArray)
                for charIndex in 0..<charKeysBase.length() {
                    guard let charValue = charKeysBase.get(charIndex).get() else {
                        result.error = errorString("InvalidParameter", details: "Encountered a non-string character key value.")
                        return result
                    }
                    var charString = WTF.String()
                    if !charValue.asString(&charString) || charString.isNull() {
                        result.error = errorString("InvalidParameter", details: "Encountered a non-string character key value.")
                        return result
                    }
                    #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
                    if !WebKit.WebAutomationSession.numGraphemeClustersIsOne(charString) {
                        result.error = errorString("InvalidParameter", details: "Invalid 'pressedCharKeys'.")
                        return result
                    }
                    #else
                    if pressedCharKeyFromString(charString.description) == nil {
                        result.error = errorString("InvalidParameter", details: "Invalid 'pressedCharKeys'.")
                        return result
                    }
                    #endif
                    parsedState.pressedCharKeys.append(charString)
                }
            } else {
                let pressedCharKeyString = stateObject.getString(WTF.String(fromUTF8: "pressedCharKey"))
                if !pressedCharKeyString.isNull() {
                    #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
                    if !WebKit.WebAutomationSession.numGraphemeClustersIsOne(pressedCharKeyString) {
                        result.error = errorString("InvalidParameter", details: "Invalid 'pressedCharKey'.")
                        return result
                    }
                    #else
                    if pressedCharKeyFromString(pressedCharKeyString.description) == nil {
                        result.error = errorString("InvalidParameter", details: "Invalid 'pressedCharKey'.")
                        return result
                    }
                    #endif
                    parsedState.pressedCharKeys.append(pressedCharKeyString)
                }
            }

            if let pressedVirtualKeysArray = stateObject.getArray(WTF.String(fromUTF8: "pressedVirtualKeys")).get() {
                let virtualKeysBase = jsonArrayBase(pressedVirtualKeysArray)
                for keyIndex in 0..<virtualKeysBase.length() {
                    guard let keyValue = virtualKeysBase.get(keyIndex).get() else {
                        result.error = errorString("InvalidParameter", details: "Encountered a non-string virtual key value.")
                        return result
                    }
                    var keyString = WTF.String()
                    if !keyValue.asString(&keyString) || keyString.isNull() {
                        result.error = errorString("InvalidParameter", details: "Encountered a non-string virtual key value.")
                        return result
                    }
                    guard let parsedVirtualKey = parseVirtualKey(keyString.description) else {
                        result.error = errorString("InvalidParameter", details: "Encountered an unknown virtual key value.")
                        return result
                    }
                    parsedState.pressedVirtualKeys.append(parsedVirtualKey)
                }
            }

            let pressedButtonString = stateObject.getString(WTF.String(fromUTF8: "pressedButton"))
            if !pressedButtonString.isNull() {
                parsedState.hasPressedButtonValue = true
                parsedState.pressedButton = parseMouseButton(pressedButtonString.description) ?? .None
            }

            let mouseInteractionString = stateObject.getString(WTF.String(fromUTF8: "mouseInteraction"))
            if !mouseInteractionString.isNull(),
                let interaction = parseMouseInteraction(mouseInteractionString.description)
            {
                parsedState.hasMouseInteractionValue = true
                parsedState.mouseInteraction = interaction
            }

            let originString = stateObject.getString(WTF.String(fromUTF8: "origin"))
            if !originString.isNull(),
                let origin = parseMouseMoveOrigin(originString.description)
            {
                parsedState.hasOriginValue = true
                parsedState.origin = origin
                if origin == .Element {
                    let nodeHandleString = stateObject.getString(WTF.String(fromUTF8: "nodeHandle"))
                    if nodeHandleString.isNull() {
                        result.error = errorString("InvalidParameter", details: "Node handle not provided for 'Element' origin")
                        return result
                    }
                    parsedState.nodeHandle = nodeHandleString
                }
            }

            if let locationObject = stateObject.getObject(WTF.String(fromUTF8: "location")).get() {
                if let x = Optional(fromCxx: locationObject.getInteger(WTF.String(fromUTF8: "x"))),
                    let y = Optional(fromCxx: locationObject.getInteger(WTF.String(fromUTF8: "y")))
                {
                    parsedState.hasLocationValue = true
                    parsedState.locationX = x
                    parsedState.locationY = y
                }
            }

            if let deltaObject = stateObject.getObject(WTF.String(fromUTF8: "delta")).get() {
                if let width = Optional(fromCxx: deltaObject.getInteger(WTF.String(fromUTF8: "width"))),
                    let height = Optional(fromCxx: deltaObject.getInteger(WTF.String(fromUTF8: "height")))
                {
                    parsedState.hasScrollDeltaValue = true
                    parsedState.scrollDeltaWidth = width
                    parsedState.scrollDeltaHeight = height
                }
            }

            if let duration = Optional(fromCxx: stateObject.getInteger(WTF.String(fromUTF8: "duration"))) {
                parsedState.hasDurationValue = true
                parsedState.durationMilliseconds = Double(duration)
            }

            parsedStep.states.append(parsedState)
        }

        result.steps.append(parsedStep)
    }

    return result
}
#endif

// MARK: - Mouse Click / Position / Touch State

@_expose(Cxx)
@used
func swiftUpdateClickCount(
    _ stateID: UInt64,
    _ isLeftButton: Bool,
    _ x: Int32,
    _ y: Int32,
    _ maxTimeSeconds: Double,
    _ maxDistance: Int32
) -> UInt32 {
    let now = WebKit.WebAutomationSession.currentMonotonicSeconds()
    return sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return 1
        }
        if !isLeftButton {
            state.lastClickPosition = nil
            state.clickCount = 1
            table.states[stateID] = state
            return 1
        }
        if let lastPos = state.lastClickPosition {
            let dx = Int64(lastPos.x) - Int64(x)
            let dy = Int64(lastPos.y) - Int64(y)
            if dx * dx + dy * dy > Int64(maxDistance) || (now - state.lastClickTimeSeconds) > maxTimeSeconds {
                state.lastClickPosition = (x, y)
                state.lastClickTimeSeconds = now
                state.clickCount = 1
                table.states[stateID] = state
                return 1
            }
            state.lastClickTimeSeconds = now
            state.clickCount &+= 1
            let updated = state.clickCount
            table.states[stateID] = state
            return updated
        }
        state.lastClickPosition = (x, y)
        state.lastClickTimeSeconds = now
        state.clickCount = 1
        table.states[stateID] = state
        return 1
    }
}

@_expose(Cxx)
@used
func swiftUpdateLastPosition(_ stateID: UInt64, _ x: Int32, _ y: Int32, _ maxDistance: Int32) {
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        if let lastClick = state.lastClickPosition {
            let dx = Int64(lastClick.x) - Int64(x)
            let dy = Int64(lastClick.y) - Int64(y)
            if dx * dx + dy * dy > Int64(maxDistance) {
                state.lastClickPosition = nil
            }
        }
        state.lastPosition = (x, y)
        table.states[stateID] = state
    }
}

@_expose(Cxx)
@used
func swiftSetSimulatingTouchInteraction(_ stateID: UInt64, _ simulating: Bool) {
    sessionStateTable.withLock { table in
        table.states[stateID]?.simulatingTouchInteraction = simulating
    }
}

// MARK: - Pending Callback Tables (Close, Flush, JS Eval, Navigation, BiDi)

@_expose(Cxx)
@used
func swiftAddPendingCloseCallback(_ stateID: UInt64, _ pageID: UInt64, _ callbackID: UInt64) -> Bool {
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return false
        }
        let isFirst = state.pendingCloseCallbacksPerPage[pageID] == nil
        state.pendingCloseCallbacksPerPage[pageID, default: []].append(callbackID)
        table.states[stateID] = state
        return isFirst
    }
}

@_expose(Cxx)
@used
func swiftHasPendingCloseCallbacks(_ stateID: UInt64, _ pageID: UInt64) -> Bool {
    sessionStateTable.withLock { table in
        table.states[stateID]?.pendingCloseCallbacksPerPage[pageID] != nil
    }
}

@_expose(Cxx)
@used
func swiftCompletePendingCloseCallbacks(_ session: WebKit.WebAutomationSession, _ pageID: UInt64) {
    let stateID = session.m_swiftStateID
    let ids: [UInt64] = sessionStateTable.withLock { table in
        table.states[stateID]?.pendingCloseCallbacksPerPage.removeValue(forKey: pageID) ?? []
    }
    let empty = WTF.String()
    for id in ids {
        session.completeVoidCallback(id, empty)
    }
}

@_expose(Cxx)
@used
func swiftReplacePendingFlushCallback(
    _ stateID: UInt64,
    _ kind: Int32,
    _ pageID: UInt64,
    _ callbackID: UInt64
) -> UInt64 {
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return 0
        }
        let previous: UInt64?
        switch kind {
        case 0:
            previous = state.pendingMouseFlushedCallbacksPerPage.updateValue(callbackID, forKey: pageID)
        case 1:
            previous = state.pendingKeyboardFlushedCallbacksPerPage.updateValue(callbackID, forKey: pageID)
        default:
            previous = state.pendingWheelFlushedCallbacksPerPage.updateValue(callbackID, forKey: pageID)
        }
        table.states[stateID] = state
        return previous ?? 0
    }
}

@_expose(Cxx)
@used
func swiftTakePendingFlushCallback(_ stateID: UInt64, _ kind: Int32, _ pageID: UInt64) -> UInt64 {
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return 0
        }
        let removed: UInt64?
        switch kind {
        case 0:
            removed = state.pendingMouseFlushedCallbacksPerPage.removeValue(forKey: pageID)
        case 1:
            removed = state.pendingKeyboardFlushedCallbacksPerPage.removeValue(forKey: pageID)
        default:
            removed = state.pendingWheelFlushedCallbacksPerPage.removeValue(forKey: pageID)
        }
        table.states[stateID] = state
        return removed ?? 0
    }
}

@_expose(Cxx)
@used
func swiftRegisterEvaluateCallback(_ stateID: UInt64, _ bucket: Int32, _ callbackID: UInt64) {
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        switch bucket {
        case 0:
            state.evaluateJavaScriptCallbackIDs.append(callbackID)
        case 1:
            state.evaluateBidiScriptCallbackIDs.insert(callbackID)
        default:
            state.evaluateBidiCallFunctionCallbackIDs.insert(callbackID)
        }
        table.states[stateID] = state
    }
}

@_expose(Cxx)
@used
func swiftTakeEvaluateCallback(_ stateID: UInt64, _ bucket: Int32, _ callbackID: UInt64) -> Bool {
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return false
        }
        let found: Bool
        switch bucket {
        case 0:
            if let index = state.evaluateJavaScriptCallbackIDs.firstIndex(of: callbackID) {
                state.evaluateJavaScriptCallbackIDs.remove(at: index)
                found = true
            } else {
                found = false
            }
        case 1:
            found = state.evaluateBidiScriptCallbackIDs.remove(callbackID) != nil
        default:
            found = state.evaluateBidiCallFunctionCallbackIDs.remove(callbackID) != nil
        }
        table.states[stateID] = state
        return found
    }
}

@_expose(Cxx)
@used
func swiftAddPendingPageNavigationCallback(
    _ stateID: UInt64,
    _ pageID: UInt64,
    _ isEager: Bool,
    _ callbackID: UInt64,
    _ hasNavigation: Bool,
    _ navProcessID: UInt64,
    _ navObjectID: UInt64,
    _ navSequenceNumber: UInt64,
    _ isForSameDocumentNavigation: Bool
) {
    let entry = PendingPageNavigationEntry(
        callbackID: callbackID,
        awaitedNavigation: hasNavigation ? NavigationKey(processID: navProcessID, objectID: navObjectID) : nil,
        awaitedSequenceNumber: hasNavigation ? navSequenceNumber : nil,
        isForSameDocumentNavigation: isForSameDocumentNavigation,
        navigationWasDestroyed: false
    )
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        if isEager {
            state.pendingEagerNavCallbacksPerPage[pageID, default: []].append(entry)
        } else {
            state.pendingNormalNavCallbacksPerPage[pageID, default: []].append(entry)
        }
        table.states[stateID] = state
    }
}

@_expose(Cxx)
@used
func swiftAddPendingFrameNavigationCallback(
    _ stateID: UInt64,
    _ processID: UInt64,
    _ objectID: UInt64,
    _ isEager: Bool,
    _ callbackID: UInt64
) {
    let frameKey = FrameKey(processID: processID, objectID: objectID)
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        if isEager {
            state.pendingEagerNavCallbacksPerFrame[frameKey, default: []].append(callbackID)
        } else {
            state.pendingNormalNavCallbacksPerFrame[frameKey, default: []].append(callbackID)
        }
        table.states[stateID] = state
    }
}

private func takeMatchingPageNavigationCallbacks(
    from map: inout [UInt64: [PendingPageNavigationEntry]],
    pageID: UInt64,
    finishedNavigation: NavigationKey?,
    finishedSequenceNumber: UInt64?,
    completeUnboundWaits: Bool,
    isSameDocumentNotification: Bool
) -> [UInt64] {
    guard let entries = map[pageID] else {
        return []
    }

    var completed: [UInt64] = []
    var remaining: [PendingPageNavigationEntry] = []
    for entry in entries {
        var shouldComplete = true
        if let awaitedNav = entry.awaitedNavigation {
            if let finishedNav = finishedNavigation, let finishedSeq = finishedSequenceNumber,
                let awaitedSeq = entry.awaitedSequenceNumber
            {
                if finishedNav != awaitedNav && finishedSeq <= awaitedSeq {
                    shouldComplete = false
                }
            } else {
                if !entry.navigationWasDestroyed || isSameDocumentNotification {
                    shouldComplete = false
                }
            }
        } else if !entry.isForSameDocumentNavigation && !completeUnboundWaits {
            shouldComplete = false
        }

        if shouldComplete {
            completed.append(entry.callbackID)
        } else {
            remaining.append(entry)
        }
    }

    if remaining.isEmpty {
        map.removeValue(forKey: pageID)
    } else {
        map[pageID] = remaining
    }
    return completed
}

@_expose(Cxx)
@used
func swiftCompletePendingPageNavigation(
    _ session: WebKit.WebAutomationSession,
    _ pageID: UInt64,
    _ isEager: Bool,
    _ hasFinishedNavigation: Bool,
    _ finishedNavProcessID: UInt64,
    _ finishedNavObjectID: UInt64,
    _ finishedNavSequenceNumber: UInt64,
    _ completeUnboundWaits: Bool,
    _ isSameDocumentNotification: Bool
) {
    let stateID = session.m_swiftStateID
    let finishedNav =
        hasFinishedNavigation
        ? NavigationKey(processID: finishedNavProcessID, objectID: finishedNavObjectID)
        : nil
    let finishedSeq: UInt64? = hasFinishedNavigation ? finishedNavSequenceNumber : nil

    let (ids, shouldStop): ([UInt64], Bool) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], false)
        }
        let completed: [UInt64]
        if isEager {
            completed = takeMatchingPageNavigationCallbacks(
                from: &state.pendingEagerNavCallbacksPerPage,
                pageID: pageID,
                finishedNavigation: finishedNav,
                finishedSequenceNumber: finishedSeq,
                completeUnboundWaits: completeUnboundWaits,
                isSameDocumentNotification: isSameDocumentNotification
            )
        } else {
            completed = takeMatchingPageNavigationCallbacks(
                from: &state.pendingNormalNavCallbacksPerPage,
                pageID: pageID,
                finishedNavigation: finishedNav,
                finishedSequenceNumber: finishedSeq,
                completeUnboundWaits: completeUnboundWaits,
                isSameDocumentNotification: isSameDocumentNotification
            )
        }
        let stop = !completed.isEmpty && !state.hasPendingNavigationCallbacks
        table.states[stateID] = state
        return (completed, stop)
    }

    if shouldStop {
        session.stopLoadTimer()
    }
    let empty = WTF.String()
    for id in ids {
        session.completeVoidCallback(id, empty)
    }
}

@_expose(Cxx)
@used
func swiftCompletePendingFrameNavigation(
    _ session: WebKit.WebAutomationSession,
    _ processID: UInt64,
    _ objectID: UInt64,
    _ isEager: Bool
) {
    let stateID = session.m_swiftStateID
    let frameKey = FrameKey(processID: processID, objectID: objectID)
    let (ids, shouldStop): ([UInt64], Bool) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], false)
        }
        let completed: [UInt64]
        if isEager {
            completed = state.pendingEagerNavCallbacksPerFrame.removeValue(forKey: frameKey) ?? []
        } else {
            completed = state.pendingNormalNavCallbacksPerFrame.removeValue(forKey: frameKey) ?? []
        }
        let stop = !completed.isEmpty && !state.hasPendingNavigationCallbacks
        table.states[stateID] = state
        return (completed, stop)
    }

    if shouldStop {
        session.stopLoadTimer()
    }
    let empty = WTF.String()
    for id in ids {
        session.completeVoidCallback(id, empty)
    }
}

@_expose(Cxx)
@used
func swiftMarkNavigationDestroyed(
    _ session: WebKit.WebAutomationSession,
    _ pageID: UInt64,
    _ navProcessID: UInt64,
    _ navObjectID: UInt64
) {
    let stateID = session.m_swiftStateID
    let navKey = NavigationKey(processID: navProcessID, objectID: navObjectID)
    let (commitIDs, shouldStop): ([UInt64], Bool) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], false)
        }
        if var normalEntries = state.pendingNormalNavCallbacksPerPage[pageID] {
            for index in normalEntries.indices where normalEntries[index].awaitedNavigation == navKey {
                normalEntries[index].navigationWasDestroyed = true
            }
            state.pendingNormalNavCallbacksPerPage[pageID] = normalEntries
        }
        if var eagerEntries = state.pendingEagerNavCallbacksPerPage[pageID] {
            for index in eagerEntries.indices where eagerEntries[index].awaitedNavigation == navKey {
                eagerEntries[index].navigationWasDestroyed = true
            }
            state.pendingEagerNavCallbacksPerPage[pageID] = eagerEntries
        }

        var completedCommitIDs: [UInt64] = []
        for index in state.bidiPendingNavigations.indices {
            let pending = state.bidiPendingNavigations[index]
            if !pending.isFragmentNavigation && pending.pageID == pageID && pending.navigationID == navKey,
                let commitID = pending.commitCallbackID
            {
                state.bidiPendingNavigations[index].commitCallbackID = nil
                completedCommitIDs.append(commitID)
            }
        }
        let stop = !completedCommitIDs.isEmpty && !state.hasPendingNavigationCallbacks
        table.states[stateID] = state
        return (completedCommitIDs, stop)
    }

    if shouldStop {
        session.stopLoadTimer()
    }
    let empty = WTF.String()
    for id in commitIDs {
        session.completeVoidCallback(id, empty)
    }
}

// MARK: - BiDi Pending Navigations & Events

#if ENABLE_WEBDRIVER_BIDI
@_expose(Cxx)
@used
func swiftCreateBidiPendingNavigation(
    _ stateID: UInt64,
    _ hasPageID: Bool,
    _ pageID: UInt64,
    _ frameProcessID: UInt64,
    _ frameObjectID: UInt64,
    _ hasNavigationID: Bool,
    _ navProcessID: UInt64,
    _ navObjectID: UInt64,
    _ isFragmentNavigation: Bool,
    _ requestedURL: consuming WTF.String,
    _ completionCallbackID: UInt64
) -> UInt64 {
    let urlString = requestedURL.description
    return sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return 0
        }
        let id = state.nextBidiPendingNavigationID
        state.nextBidiPendingNavigationID &+= 1
        let entry = BidiPendingNavigationEntry(
            id: id,
            pageID: hasPageID ? pageID : nil,
            frameKey: FrameKey(processID: frameProcessID, objectID: frameObjectID),
            navigationID: hasNavigationID ? NavigationKey(processID: navProcessID, objectID: navObjectID) : nil,
            failed: false,
            isFragmentNavigation: isFragmentNavigation,
            commitCallbackID: nil,
            completionCallbackID: completionCallbackID,
            requestedURL: urlString
        )
        state.bidiPendingNavigations.append(entry)
        table.states[stateID] = state
        return id
    }
}

@_expose(Cxx)
@used
func swiftSetBidiPendingCommitCallback(
    _ stateID: UInt64,
    _ pendingID: UInt64,
    _ commitCallbackID: UInt64
) -> Bool {
    sessionStateTable.withLock { table in
        guard var state = table.states[stateID],
            let index = state.bidiPendingNavigations.firstIndex(where: { $0.id == pendingID })
        else {
            return false
        }
        let entry = state.bidiPendingNavigations[index]
        if entry.pageID != nil && entry.navigationID == nil {
            return false
        }
        state.bidiPendingNavigations[index].commitCallbackID = commitCallbackID
        table.states[stateID] = state
        return true
    }
}

@_expose(Cxx)
struct SwiftBidiFinishedNavigation {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var hasNavigationIDValue: Bool = false
    fileprivate var navProcessID: UInt64 = 0
    fileprivate var navObjectID: UInt64 = 0
    fileprivate var failed: Bool = false
    fileprivate var requestedURL: WTF.String = WTF.String()

    init(
        hasNavigationID: Bool = false,
        navProcessID: UInt64 = 0,
        navObjectID: UInt64 = 0,
        failed: Bool = false,
        requestedURL: WTF.String = WTF.String()
    ) {
        self.hasNavigationIDValue = hasNavigationID
        self.navProcessID = navProcessID
        self.navObjectID = navObjectID
        self.failed = failed
        self.requestedURL = requestedURL
    }

    @used
    func hasNavigationID() -> Bool { hasNavigationIDValue }
    @used
    func getNavProcessID() -> UInt64 { navProcessID }
    @used
    func getNavObjectID() -> UInt64 { navObjectID }
    @used
    func getFailed() -> Bool { failed }
    @used
    func getRequestedURL() -> WTF.String { requestedURL }
}

@available(*, unavailable)
extension SwiftBidiFinishedNavigation: Sendable {}

@_expose(Cxx)
struct SwiftOptionalNavigationID {
    @used
    static let cxxTypeMetadata: Any.Type = Self.self
    fileprivate var found: Bool = false
    fileprivate var processID: UInt64 = 0
    fileprivate var objectID: UInt64 = 0

    @used
    func getFound() -> Bool { found }
    @used
    func getProcessID() -> UInt64 { processID }
    @used
    func getObjectID() -> UInt64 { objectID }
}

@_expose(Cxx)
@used
func swiftFinishBidiPendingNavigation(
    _ stateID: UInt64,
    _ pendingID: UInt64
) -> SwiftBidiFinishedNavigation {
    let removed: BidiPendingNavigationEntry? = sessionStateTable.withLock { table in
        guard var state = table.states[stateID],
            let index = state.bidiPendingNavigations.firstIndex(where: { $0.id == pendingID })
        else {
            return nil
        }
        let entry = state.bidiPendingNavigations.remove(at: index)
        table.states[stateID] = state
        return entry
    }
    guard let removed else {
        return SwiftBidiFinishedNavigation()
    }
    return SwiftBidiFinishedNavigation(
        hasNavigationID: removed.navigationID != nil,
        navProcessID: removed.navigationID?.processID ?? 0,
        navObjectID: removed.navigationID?.objectID ?? 0,
        failed: removed.failed,
        requestedURL: WTF.String(fromUTF8: removed.requestedURL)
    )
}

@_expose(Cxx)
@used
func swiftRecordNavigationIDForPendingBidiNavigation(
    _ stateID: UInt64,
    _ isMainFrame: Bool,
    _ hasPageID: Bool,
    _ pageID: UInt64,
    _ frameProcessID: UInt64,
    _ frameObjectID: UInt64,
    _ hasNavID: Bool,
    _ navProcessID: UInt64,
    _ navObjectID: UInt64
) {
    guard hasNavID else {
        return
    }
    let frameKey = FrameKey(processID: frameProcessID, objectID: frameObjectID)
    let targetPageID: UInt64? = hasPageID ? pageID : nil
    let navKey = NavigationKey(processID: navProcessID, objectID: navObjectID)

    sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        for index in state.bidiPendingNavigations.indices
        where state.bidiPendingNavigations[index].navigationID == nil
            && state.bidiPendingNavigations[index]
                .matches(
                    isMainFrame: isMainFrame,
                    pageID: targetPageID,
                    frameKey: frameKey
                )
        {
            state.bidiPendingNavigations[index].navigationID = navKey
            table.states[stateID] = state
            return
        }
    }
}

@_expose(Cxx)
@used
func swiftCompleteBidiCommitWaitsForCommitted(
    _ session: WebKit.WebAutomationSession,
    _ isMainFrame: Bool,
    _ hasPageID: Bool,
    _ pageID: UInt64,
    _ frameProcessID: UInt64,
    _ frameObjectID: UInt64,
    _ hasNavID: Bool,
    _ navProcessID: UInt64,
    _ navObjectID: UInt64
) {
    guard hasNavID else {
        return
    }
    let stateID = session.m_swiftStateID
    let frameKey = FrameKey(processID: frameProcessID, objectID: frameObjectID)
    let targetPageID: UInt64? = hasPageID ? pageID : nil
    let navKey = NavigationKey(processID: navProcessID, objectID: navObjectID)

    let (ids, shouldStop): ([UInt64], Bool) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], false)
        }
        var committedIndex: Int?
        for index in state.bidiPendingNavigations.indices {
            let pending = state.bidiPendingNavigations[index]
            if pending.navigationID == navKey
                && pending.matches(isMainFrame: isMainFrame, pageID: targetPageID, frameKey: frameKey)
            {
                committedIndex = index
            }
        }
        guard let lastCommittedIndex = committedIndex else {
            return ([], false)
        }

        var completed: [UInt64] = []
        for index in 0...lastCommittedIndex {
            let pending = state.bidiPendingNavigations[index]
            if pending.matches(isMainFrame: isMainFrame, pageID: targetPageID, frameKey: frameKey),
                let commitID = pending.commitCallbackID
            {
                state.bidiPendingNavigations[index].commitCallbackID = nil
                completed.append(commitID)
            }
        }
        let stop = !completed.isEmpty && !state.hasPendingNavigationCallbacks
        table.states[stateID] = state
        return (completed, stop)
    }

    if shouldStop {
        session.stopLoadTimer()
    }
    let empty = WTF.String()
    for id in ids {
        session.completeVoidCallback(id, empty)
    }
}

@_expose(Cxx)
@used
func swiftMarkBidiNavigationFailed(
    _ session: WebKit.WebAutomationSession,
    _ isMainFrame: Bool,
    _ hasPageID: Bool,
    _ pageID: UInt64,
    _ frameProcessID: UInt64,
    _ frameObjectID: UInt64,
    _ hasNavID: Bool,
    _ navProcessID: UInt64,
    _ navObjectID: UInt64
) {
    let stateID = session.m_swiftStateID
    let frameKey = FrameKey(processID: frameProcessID, objectID: frameObjectID)
    let targetPageID: UInt64? = hasPageID ? pageID : nil
    let navKey: NavigationKey? = hasNavID ? NavigationKey(processID: navProcessID, objectID: navObjectID) : nil

    let (ids, shouldStop): ([UInt64], Bool) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], false)
        }
        for index in state.bidiPendingNavigations.indices {
            if !state.bidiPendingNavigations[index]
                .matches(
                    isMainFrame: isMainFrame,
                    pageID: targetPageID,
                    frameKey: frameKey
                )
            {
                continue
            }
            if navKey == nil {
                state.bidiPendingNavigations[index].failed = true
                break
            }
            if state.bidiPendingNavigations[index].navigationID == navKey {
                state.bidiPendingNavigations[index].failed = true
            }
        }

        var completed: [UInt64] = []
        for index in state.bidiPendingNavigations.indices {
            let pending = state.bidiPendingNavigations[index]
            if pending.failed
                && pending.matches(isMainFrame: isMainFrame, pageID: targetPageID, frameKey: frameKey),
                let commitID = pending.commitCallbackID
            {
                state.bidiPendingNavigations[index].commitCallbackID = nil
                completed.append(commitID)
            }
        }
        let stop = !completed.isEmpty && !state.hasPendingNavigationCallbacks
        table.states[stateID] = state
        return (completed, stop)
    }

    if shouldStop {
        session.stopLoadTimer()
    }
    let empty = WTF.String()
    for id in ids {
        session.completeVoidCallback(id, empty)
    }
}

@_expose(Cxx)
@used
func swiftCompleteBidiCommitWaitsForNavID(
    _ session: WebKit.WebAutomationSession,
    _ isMainFrame: Bool,
    _ hasPageID: Bool,
    _ pageID: UInt64,
    _ frameProcessID: UInt64,
    _ frameObjectID: UInt64,
    _ navProcessID: UInt64,
    _ navObjectID: UInt64
) {
    let stateID = session.m_swiftStateID
    let frameKey = FrameKey(processID: frameProcessID, objectID: frameObjectID)
    let targetPageID: UInt64? = hasPageID ? pageID : nil
    let navKey = NavigationKey(processID: navProcessID, objectID: navObjectID)

    let (ids, shouldStop): ([UInt64], Bool) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], false)
        }
        var completed: [UInt64] = []
        for index in state.bidiPendingNavigations.indices {
            let pending = state.bidiPendingNavigations[index]
            if pending.navigationID == navKey
                && pending.matches(isMainFrame: isMainFrame, pageID: targetPageID, frameKey: frameKey),
                let commitID = pending.commitCallbackID
            {
                state.bidiPendingNavigations[index].commitCallbackID = nil
                completed.append(commitID)
            }
        }
        let stop = !completed.isEmpty && !state.hasPendingNavigationCallbacks
        table.states[stateID] = state
        return (completed, stop)
    }

    if shouldStop {
        session.stopLoadTimer()
    }
    let empty = WTF.String()
    for id in ids {
        session.completeVoidCallback(id, empty)
    }
}

@_expose(Cxx)
@used
func swiftFindPendingFragmentNavigationID(
    _ stateID: UInt64,
    _ isMainFrame: Bool,
    _ hasPageID: Bool,
    _ pageID: UInt64,
    _ frameProcessID: UInt64,
    _ frameObjectID: UInt64
) -> SwiftOptionalNavigationID {
    let frameKey = FrameKey(processID: frameProcessID, objectID: frameObjectID)
    let targetPageID: UInt64? = hasPageID ? pageID : nil

    let found: NavigationKey? = sessionStateTable.withLock { table in
        guard let state = table.states[stateID] else {
            return nil
        }
        for pending in state.bidiPendingNavigations {
            if pending.isFragmentNavigation,
                let navID = pending.navigationID,
                pending.matches(isMainFrame: isMainFrame, pageID: targetPageID, frameKey: frameKey)
            {
                return navID
            }
        }
        return nil
    }
    guard let found else {
        return SwiftOptionalNavigationID()
    }
    return SwiftOptionalNavigationID(found: true, processID: found.processID, objectID: found.objectID)
}

@_expose(Cxx)
@used
func swiftCompleteBidiFragmentCommitWaits(
    _ session: WebKit.WebAutomationSession,
    _ isMainFrame: Bool,
    _ hasPageID: Bool,
    _ pageID: UInt64,
    _ frameProcessID: UInt64,
    _ frameObjectID: UInt64
) {
    let stateID = session.m_swiftStateID
    let frameKey = FrameKey(processID: frameProcessID, objectID: frameObjectID)
    let targetPageID: UInt64? = hasPageID ? pageID : nil

    let (ids, shouldStop): ([UInt64], Bool) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], false)
        }
        var completed: [UInt64] = []
        for index in state.bidiPendingNavigations.indices {
            let pending = state.bidiPendingNavigations[index]
            if pending.isFragmentNavigation
                && pending.matches(isMainFrame: isMainFrame, pageID: targetPageID, frameKey: frameKey),
                let commitID = pending.commitCallbackID
            {
                state.bidiPendingNavigations[index].commitCallbackID = nil
                completed.append(commitID)
            }
        }
        let stop = !completed.isEmpty && !state.hasPendingNavigationCallbacks
        table.states[stateID] = state
        return (completed, stop)
    }

    if shouldStop {
        session.stopLoadTimer()
    }
    let empty = WTF.String()
    for id in ids {
        session.completeVoidCallback(id, empty)
    }
}

@_expose(Cxx)
@used
func swiftLogEntryLevel(_ messageType: Int32, _ messageLevel: Int32) -> WTF.String {
    // JSC::MessageType: Log=0, Dir=1, DirXML=2, Table=3, Trace=4, StartGroup=5, StartGroupCollapsed=6, EndGroup=7, Clear=8, Assert=9
    // JSC::MessageLevel: Log=0, Warning=1, Error=2, Debug=3, Info=4
    if messageType == 9 || messageLevel == 2 {
        return WTF.String(fromUTF8: "error")
    }
    if messageType == 4 || messageLevel == 3 {
        return WTF.String(fromUTF8: "debug")
    }
    if messageLevel == 1 {
        return WTF.String(fromUTF8: "warn")
    }
    return WTF.String(fromUTF8: "info")
}

@_expose(Cxx)
@used
func swiftLogEntryMethodName(_ messageType: Int32, _ messageLevel: Int32) -> WTF.String {
    if messageType == 9 {
        return WTF.String(fromUTF8: "assert")
    }
    if messageType == 4 {
        return WTF.String(fromUTF8: "trace")
    }
    if messageLevel == 1 {
        return WTF.String(fromUTF8: "warn")
    }
    if messageLevel == 2 {
        return WTF.String(fromUTF8: "error")
    }
    if messageLevel == 3 {
        return WTF.String(fromUTF8: "debug")
    }
    return WTF.String(fromUTF8: "log")
}

@_expose(Cxx)
@used
func swiftLogEntryType(_ isJSSource: Bool) -> WTF.String {
    WTF.String(fromUTF8: isJSSource ? "javascript" : "console")
}
#endif

// MARK: - Page Close & JavaScript Dialog Draining

@_expose(Cxx)
@used
func swiftDrainPageCloseNavigationCallbacks(
    _ session: WebKit.WebAutomationSession,
    _ pageID: UInt64,
    _ ownedFrameIDs: consuming SwiftUInt64List
) {
    let stateID = session.m_swiftStateID
    var ownedFrames: Set<FrameKey> = []
    var idx = 0
    while idx + 1 < ownedFrameIDs.getCount() {
        ownedFrames.insert(FrameKey(processID: ownedFrameIDs.valueAt(idx), objectID: ownedFrameIDs.valueAt(idx + 1)))
        idx += 2
    }

    let callbackIDs: [UInt64] = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return []
        }
        var collected: [UInt64] = []
        if let normal = state.pendingNormalNavCallbacksPerPage.removeValue(forKey: pageID) {
            collected.append(contentsOf: normal.map(\.callbackID))
        }
        if let eager = state.pendingEagerNavCallbacksPerPage.removeValue(forKey: pageID) {
            collected.append(contentsOf: eager.map(\.callbackID))
        }

        for frameKey in Array(state.pendingNormalNavCallbacksPerFrame.keys) where ownedFrames.contains(frameKey) {
            collected.append(contentsOf: state.pendingNormalNavCallbacksPerFrame.removeValue(forKey: frameKey) ?? [])
        }
        for frameKey in Array(state.pendingEagerNavCallbacksPerFrame.keys) where ownedFrames.contains(frameKey) {
            collected.append(contentsOf: state.pendingEagerNavCallbacksPerFrame.removeValue(forKey: frameKey) ?? [])
        }

        for index in state.bidiPendingNavigations.indices {
            let pending = state.bidiPendingNavigations[index]
            let matchesPage = pending.pageID == pageID || (pending.pageID == nil && ownedFrames.contains(pending.frameKey))
            if matchesPage, let commitID = pending.commitCallbackID {
                state.bidiPendingNavigations[index].commitCallbackID = nil
                collected.append(commitID)
            }
        }

        table.states[stateID] = state
        return collected
    }

    let windowNotFound = errorString("WindowNotFound")
    for id in callbackIDs {
        session.completeVoidCallback(id, windowNotFound)
    }
}

@_expose(Cxx)
@used
func swiftCreateUInt64List() -> SwiftUInt64List {
    SwiftUInt64List()
}

@_expose(Cxx)
@used
func swiftDrainAllPendingNavigationFrameKeys(_ stateID: UInt64) -> SwiftUInt64List {
    let keys: [FrameKey] = sessionStateTable.withLock { table in
        guard let state = table.states[stateID] else {
            return []
        }
        var set = Set(state.pendingNormalNavCallbacksPerFrame.keys)
        set.formUnion(state.pendingEagerNavCallbacksPerFrame.keys)
        for pending in state.bidiPendingNavigations where pending.pageID == nil {
            set.insert(pending.frameKey)
        }
        return Array(set)
    }
    var values: [UInt64] = []
    values.reserveCapacity(keys.count * 2)
    for key in keys {
        values.append(key.processID)
        values.append(key.objectID)
    }
    return SwiftUInt64List(values)
}

@_expose(Cxx)
@used
func swiftDrainForJavaScriptDialog(
    _ session: WebKit.WebAutomationSession,
    _ isPageLoading: Bool
) {
    let stateID = session.m_swiftStateID

    if isPageLoading {
        session.stopLoadTimer()
        let (frameBatches, pageBatches): ([(FrameKey, [UInt64])], [(UInt64, [UInt64])]) = sessionStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return ([], [])
            }
            let frames = state.pendingNormalNavCallbacksPerFrame.map { ($0.key, $0.value) }
            state.pendingNormalNavCallbacksPerFrame.removeAll()
            let pages = state.pendingNormalNavCallbacksPerPage.map { ($0.key, $0.value.map(\.callbackID)) }
            state.pendingNormalNavCallbacksPerPage.removeAll()
            table.states[stateID] = state
            return (frames, pages)
        }
        let timeoutError = errorString("Timeout")
        for (frameKey, callbackIDs) in frameBatches {
            let ignoreTimeout = session.isShowingJavaScriptDialogForFrameID(frameKey.processID, frameKey.objectID)
            for id in callbackIDs {
                session.completeVoidCallback(id, ignoreTimeout ? WTF.String() : timeoutError)
            }
        }
        for (pageID, callbackIDs) in pageBatches {
            let ignoreTimeout = session.isShowingJavaScriptDialogForPageID(pageID)
            for id in callbackIDs {
                session.completeVoidCallback(id, ignoreTimeout ? WTF.String() : timeoutError)
            }
        }
    }

    let (jsCallbacks, flushCallbacks): ([UInt64], [UInt64]) = sessionStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return ([], [])
        }
        let js = state.evaluateJavaScriptCallbackIDs
        state.evaluateJavaScriptCallbackIDs.removeAll()

        var flushes: [UInt64] = []
        flushes.append(contentsOf: state.pendingMouseFlushedCallbacksPerPage.values)
        state.pendingMouseFlushedCallbacksPerPage.removeAll()
        flushes.append(contentsOf: state.pendingKeyboardFlushedCallbacksPerPage.values)
        state.pendingKeyboardFlushedCallbacksPerPage.removeAll()
        flushes.append(contentsOf: state.pendingWheelFlushedCallbacksPerPage.values)
        state.pendingWheelFlushedCallbacksPerPage.removeAll()

        table.states[stateID] = state
        return (js, flushes)
    }

    let nullLiteral = WTF.String(fromUTF8: "null")
    for id in jsCallbacks {
        session.completeStringCallback(id, nullLiteral, WTF.String())
    }
    for id in flushCallbacks {
        session.completeVoidCallback(id, WTF.String())
    }
}

// MARK: - WebAutomationSession @cxx @implementation

extension WebKit.WebAutomationSession {
    @cxx
    @implementation
    func terminate() {
        let stateID = m_swiftStateID
        let callbackIDs: [UInt64] = sessionStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return []
            }
            var collected: [UInt64] = []
            for ids in state.pendingCloseCallbacksPerPage.values {
                collected.append(contentsOf: ids)
            }
            state.pendingCloseCallbacksPerPage.removeAll()

            collected.append(contentsOf: state.pendingKeyboardFlushedCallbacksPerPage.values)
            state.pendingKeyboardFlushedCallbacksPerPage.removeAll()
            collected.append(contentsOf: state.pendingMouseFlushedCallbacksPerPage.values)
            state.pendingMouseFlushedCallbacksPerPage.removeAll()
            collected.append(contentsOf: state.pendingWheelFlushedCallbacksPerPage.values)
            state.pendingWheelFlushedCallbacksPerPage.removeAll()

            table.states[stateID] = state
            return collected
        }

        let internalError = errorString("InternalError")
        for id in callbackIDs {
            completeVoidCallback(id, internalError)
        }

        finishTerminate()
    }

    private func didDestroyFrameKey(_ frameKey: FrameKey) {
        let stateID = m_swiftStateID
        let (frameNavIDs, bidiCommitIDs, shouldStopTimer): ([UInt64], [UInt64], Bool) = sessionStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return ([], [], false)
            }
            if let handle = state.webFrameHandleMap.removeValue(forKey: frameKey) {
                state.handleWebFrameMap.removeValue(forKey: handle)
            }

            var navIDs: [UInt64] = []
            if let normal = state.pendingNormalNavCallbacksPerFrame.removeValue(forKey: frameKey) {
                navIDs.append(contentsOf: normal)
            }
            if let eager = state.pendingEagerNavCallbacksPerFrame.removeValue(forKey: frameKey) {
                navIDs.append(contentsOf: eager)
            }

            state.knownNodeReferences.removeValue(forKey: frameKey)

            var commitIDs: [UInt64] = []
            for index in state.bidiPendingNavigations.indices {
                let pending = state.bidiPendingNavigations[index]
                if pending.pageID == nil && pending.frameKey == frameKey,
                    let commitID = pending.commitCallbackID
                {
                    state.bidiPendingNavigations[index].commitCallbackID = nil
                    commitIDs.append(commitID)
                }
            }
            state.bidiPendingNavigations.removeAll { $0.pageID == nil && $0.frameKey == frameKey }

            let stop = !commitIDs.isEmpty && !state.hasPendingNavigationCallbacks
            table.states[stateID] = state
            return (navIDs, commitIDs, stop)
        }

        let frameNotFound = errorString("FrameNotFound")
        for id in frameNavIDs {
            completeVoidCallback(id, frameNotFound)
        }
        if shouldStopTimer {
            stopLoadTimer()
        }
        for id in bidiCommitIDs {
            completeVoidCallback(id, frameNotFound)
        }
    }

    @cxx
    @implementation
    func didDestroyFrame(_ frameID: WebCore.FrameIdentifier) {
        let frameKey = FrameKey(
            processID: 0,
            objectID: frameID.toUInt64()
        )
        didDestroyFrameKey(frameKey)
    }

    @cxx
    @implementation
    func transferKnownNodeReferences(
        _ oldFrameID: WebCore.FrameIdentifier,
        _ newFrameID: WebCore.FrameIdentifier
    ) {
        let stateID = m_swiftStateID
        let oldKey = FrameKey(
            processID: 0,
            objectID: oldFrameID.toUInt64()
        )
        let newKey = FrameKey(
            processID: 0,
            objectID: newFrameID.toUInt64()
        )

        sessionStateTable.withLock { table in
            guard var state = table.states[stateID],
                let oldReferences = state.knownNodeReferences.removeValue(forKey: oldKey),
                !oldReferences.isEmpty
            else {
                return
            }
            var destination = state.knownNodeReferences[newKey] ?? OrderedStringSet()
            for reference in oldReferences.elements {
                destination.insert(reference)
            }
            while destination.count > maxKnownNodeReferencesPerFrame {
                destination.removeFirst()
            }
            state.knownNodeReferences[newKey] = destination
            table.states[stateID] = state
        }
    }

    @cxx
    @implementation
    func forgetDestroyedFrames() {
        let stateID = m_swiftStateID
        let keys: [FrameKey] = sessionStateTable.withLock { table in
            guard let state = table.states[stateID] else {
                return []
            }
            return Array(state.webFrameHandleMap.keys)
        }
        for key in keys where !frameExists(key.processID, key.objectID) {
            didDestroyFrameKey(key)
        }
    }

    @cxx
    @implementation
    func hasPendingNavigationCallbacks() -> Bool {
        let stateID = m_swiftStateID
        return sessionStateTable.withLock { table in
            table.states[stateID]?.hasPendingNavigationCallbacks ?? false
        }
    }

    @cxx
    @implementation
    func startLoadTimer(_ timeout: WTF.Seconds) {
        if timeout.isInfinity() {
            stopLoadTimer()
            return
        }
        startLoadTimerOneShot(timeout.value())
    }

    @cxx
    @implementation
    func loadTimerFired() {
        let stateID = m_swiftStateID
        let (normalFrames, eagerFrames, normalPages, eagerPages, bidiCommits):
            (
                [(FrameKey, [UInt64])],
                [(FrameKey, [UInt64])],
                [(UInt64, [UInt64])],
                [(UInt64, [UInt64])],
                [UInt64]
            ) = sessionStateTable.withLock { table in
                guard var state = table.states[stateID] else {
                    return ([], [], [], [], [])
                }
                let nf = state.pendingNormalNavCallbacksPerFrame.map { ($0.key, $0.value) }
                state.pendingNormalNavCallbacksPerFrame.removeAll()
                let ef = state.pendingEagerNavCallbacksPerFrame.map { ($0.key, $0.value) }
                state.pendingEagerNavCallbacksPerFrame.removeAll()
                let np = state.pendingNormalNavCallbacksPerPage.map { ($0.key, $0.value.map(\.callbackID)) }
                state.pendingNormalNavCallbacksPerPage.removeAll()
                let ep = state.pendingEagerNavCallbacksPerPage.map { ($0.key, $0.value.map(\.callbackID)) }
                state.pendingEagerNavCallbacksPerPage.removeAll()

                var commits: [UInt64] = []
                for index in state.bidiPendingNavigations.indices {
                    if let commitID = state.bidiPendingNavigations[index].commitCallbackID {
                        state.bidiPendingNavigations[index].commitCallbackID = nil
                        commits.append(commitID)
                    }
                }
                table.states[stateID] = state
                return (nf, ef, np, ep, commits)
            }

        let timeoutError = errorString("Timeout")

        for (frameKey, ids) in normalFrames {
            let ignoreTimeout = isShowingJavaScriptDialogForFrameID(frameKey.processID, frameKey.objectID)
            for id in ids {
                completeVoidCallback(id, ignoreTimeout ? WTF.String() : timeoutError)
            }
        }
        for (frameKey, ids) in eagerFrames {
            let ignoreTimeout = isShowingJavaScriptDialogForFrameID(frameKey.processID, frameKey.objectID)
            for id in ids {
                completeVoidCallback(id, ignoreTimeout ? WTF.String() : timeoutError)
            }
        }
        for (pageID, ids) in normalPages {
            let ignoreTimeout = isShowingJavaScriptDialogForPageID(pageID)
            for id in ids {
                completeVoidCallback(id, ignoreTimeout ? WTF.String() : timeoutError)
            }
        }
        for (pageID, ids) in eagerPages {
            let ignoreTimeout = isShowingJavaScriptDialogForPageID(pageID)
            for id in ids {
                completeVoidCallback(id, ignoreTimeout ? WTF.String() : timeoutError)
            }
        }
        for id in bidiCommits {
            completeVoidCallback(id, timeoutError)
        }
    }

    @cxx
    @implementation
    func isSimulatingUserInteraction() -> Bool {
        let stateID = m_swiftStateID
        return sessionStateTable.withLock { table in
            guard let state = table.states[stateID] else {
                return false
            }
            #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
            if !state.pendingMouseFlushedCallbacksPerPage.isEmpty {
                return true
            }
            #endif
            #if ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS
            if !state.pendingKeyboardFlushedCallbacksPerPage.isEmpty {
                return true
            }
            #endif
            #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
            if !state.pendingWheelFlushedCallbacksPerPage.isEmpty {
                return true
            }
            #endif
            #if ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
            if state.simulatingTouchInteraction {
                return true
            }
            #endif
            return false
        }
    }

    #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
    @cxx
    @implementation
    func resetMouseState() {
        let stateID = m_swiftStateID
        sessionStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return
            }
            state.clickCount = 1
            state.lastPosition = nil
            state.lastClickPosition = nil
            table.states[stateID] = state
        }
        m_clickCount = 1
        syncLastPosition(false, 0, 0)
    }

    @cxx
    @implementation
    func clearDoubleClicks() {
        let stateID = m_swiftStateID
        sessionStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return
            }
            state.clickCount = 1
            state.lastClickPosition = nil
            table.states[stateID] = state
        }
        m_clickCount = 1
    }

    @cxx
    @implementation
    func forgetPressedMouseButton(_ button: WebKit.MouseButton) {
        let stateID = m_swiftStateID
        sessionStateTable.withLock { table in
            table.states[stateID]?.mouseButtonsCurrentlyDown[Int32(button.rawValue)] = false
        }
        syncMouseButtonDown(button, false)
    }
    #endif

    #if ENABLE_WEBDRIVER_BIDI
    @cxx
    @implementation
    func webProcessDidTerminate(_ processIdentifier: WebCore.ProcessIdentifier) {
        notifyRealmsDestroyedForProcess(processIdentifier)
    }
    #endif
}
