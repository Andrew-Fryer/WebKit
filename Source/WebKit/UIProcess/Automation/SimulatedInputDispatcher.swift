// Copyright (C) 2018, 2019, 2026 Apple Inc. All rights reserved.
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

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS

internal import Synchronization
internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

#if !canImport(Darwin)
extension WebKit.AutomationCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebKit.OptionalAutomationCommandError
}

extension WebKit.SwiftResolvedLocationCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebKit.SwiftResolvedLocation
}
#endif

private let interpolationStepIntervalSeconds = 0.016
private let maximumInterpolationSteps = 50

private struct IntPointValue: Equatable, Sendable {
    var x: Int32
    var y: Int32

    init(x: Int32, y: Int32) {
        self.x = x
        self.y = y
    }

    init(_ point: WebCore.IntPoint) {
        self.x = point.x()
        self.y = point.y()
    }

    var cxx: WebCore.IntPoint {
        WebCore.IntPoint(x, y)
    }

    func moved(by offset: IntPointValue) -> IntPointValue {
        IntPointValue(x: x &+ offset.x, y: y &+ offset.y)
    }
}

private struct IntSizeValue: Equatable, Sendable {
    var width: Int32
    var height: Int32

    init(width: Int32, height: Int32) {
        self.width = width
        self.height = height
    }

    init(_ size: WebCore.IntSize) {
        self.width = size.width()
        self.height = size.height()
    }

    var isZero: Bool {
        width == 0 && height == 0
    }

    var cxx: WebCore.IntSize {
        WebCore.IntSize(width, height)
    }
}

private struct ViewportValue: Sendable {
    var originX: Float
    var originY: Float
    var width: Float
    var height: Float

    init(_ viewport: WebKit.SimulatedInputViewport) {
        self.originX = viewport.originInMainFrameViewport.x()
        self.originY = viewport.originInMainFrameViewport.y()
        self.width = viewport.size.width()
        self.height = viewport.size.height()
    }

    var flooredOrigin: IntPointValue {
        flooredIntPointValue(x: originX, y: originY)
    }
}

private struct RunOptionsValue: Sendable {
    var viewport: ViewportValue?
    var interpolatePointerMoves = false
    var elementOriginHandleKind = WebKit.NodeHandleKind.WebElementReference
    var scrollDeltasArePerAction = false
    var interpolateScrolls = false

    init() {}

    init(_ options: WebKit.SimulatedInputRunOptions) {
        if let viewport = Optional(fromCxx: options.viewport) {
            self.viewport = ViewportValue(viewport)
        }
        self.interpolatePointerMoves = options.interpolatePointerMoves
        self.elementOriginHandleKind = options.elementOriginHandleKind
        self.scrollDeltasArePerAction = options.scrollDeltasArePerAction
        self.interpolateScrolls = options.interpolateScrolls
    }
}

private struct AutomationErrorValue: Sendable {
    var type: Inspector.`Protocol`.Automation.ErrorMessage
    var message: Swift.String?

    init(type: Inspector.`Protocol`.Automation.ErrorMessage, message: Swift.String? = nil) {
        self.type = type
        self.message = message
    }

    init(_ error: WebKit.AutomationCommandError) {
        self.type = error.type
        if let msg = Optional(fromCxx: error.message) {
            self.message = msg.description
        }
    }

    var cxx: WebKit.AutomationCommandError {
        let messageString = message.map { WTF.String(fromUTF8: $0) } ?? WTF.String()
        return WebKit.SimulatedInputDispatcher.makeAutomationCommandError(type, messageString)
    }
}

#if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
private typealias SwiftCharKey = Swift.String
#else
private typealias SwiftCharKey = UInt32
#endif

private struct VirtualKeyPair: Equatable, Sendable {
    var normalizedKey: WebKit.VirtualKey
    var rawKey: WebKit.VirtualKey
}

private struct InputSourceStateValue: Equatable, Sendable {
    var pressedCharKeys: [SwiftCharKey] = []
    var pressedVirtualKeys: [VirtualKeyPair] = []
    var pressedMouseButton: WebKit.MouseButton?
    var mouseInteraction: WebKit.MouseInteraction?
    var origin: WebKit.MouseMoveOrigin?
    var nodeHandle: Swift.String?
    var location: IntPointValue?
    var scrollDelta: IntSizeValue?
    var durationSeconds: Double?

    init() {}

    init(_ state: WebKit.SwiftSimulatedInputSourceState) {
        let charCount = state.pressedCharKeys.size()
        if charCount > 0 {
            pressedCharKeys.reserveCapacity(charCount)
            for index in 0..<charCount {
                #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
                pressedCharKeys.append(state.pressedCharKeys[index].description)
                #else
                pressedCharKeys.append(state.pressedCharKeys[index].value)
                #endif
            }
        }

        let virtualCount = state.pressedVirtualKeys.size()
        if virtualCount > 0 {
            pressedVirtualKeys.reserveCapacity(virtualCount)
            for index in 0..<virtualCount {
                let entry = state.pressedVirtualKeys[index]
                pressedVirtualKeys.append(VirtualKeyPair(normalizedKey: entry.normalizedKey, rawKey: entry.rawKey))
            }
        }

        pressedMouseButton = Optional(fromCxx: state.pressedMouseButton)
        mouseInteraction = Optional(fromCxx: state.mouseInteraction)
        origin = Optional(fromCxx: state.origin)
        if let handle = Optional(fromCxx: state.nodeHandle) {
            nodeHandle = handle.description
        }
        if let point = Optional(fromCxx: state.location) {
            location = IntPointValue(point)
        }
        if let delta = Optional(fromCxx: state.scrollDelta) {
            scrollDelta = IntSizeValue(delta)
        }
        if let duration = Optional(fromCxx: state.duration) {
            durationSeconds = duration.value()
        }
    }

    func toCxx() -> WebKit.SwiftSimulatedInputSourceState {
        var result = WebKit.SwiftSimulatedInputSourceState()
        for charKey in pressedCharKeys {
            #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
            result.pressedCharKeys.append(consuming: WTF.String(fromUTF8: charKey))
            #else
            if let scalar = Unicode.Scalar(charKey) {
                result.pressedCharKeys.append(consuming: scalar)
            }
            #endif
        }
        for pair in pressedVirtualKeys {
            var entry = WebKit.SwiftSimulatedInputVirtualKeyEntry()
            entry.normalizedKey = pair.normalizedKey
            entry.rawKey = pair.rawKey
            result.pressedVirtualKeys.append(consuming: entry)
        }
        if let pressedMouseButton {
            result.pressedMouseButton = .init(pressedMouseButton)
        }
        if let mouseInteraction {
            result.mouseInteraction = .init(mouseInteraction)
        }
        if let origin {
            result.origin = .init(origin)
        }
        if let nodeHandle {
            result.nodeHandle = .init(WTF.String(fromUTF8: nodeHandle))
        }
        if let location {
            result.location = .init(location.cxx)
        }
        if let scrollDelta {
            result.scrollDelta = .init(scrollDelta.cxx)
        }
        if let durationSeconds {
            result.duration = .init(WTF.Seconds(durationSeconds))
        }
        return result
    }
}

private struct KeyFrameEntry: Sendable {
    var inputSourceIndex: UInt32
    var state: InputSourceStateValue
}

private struct KeyFrame: Sendable {
    var states: [KeyFrameEntry] = []
    var isResetKeyFrame = false

    func maximumDurationSeconds() -> Double {
        var result = 0.0
        for entry in states {
            result = max(result, entry.state.durationSeconds ?? 0.0)
        }
        return result
    }
}

#if ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS
private enum KeyboardKeyValue: Sendable {
    case virtualKey(WebKit.VirtualKey)
    case charKey(SwiftCharKey)
}

private struct KeyboardInteractionItem: Sendable {
    var interaction: WebKit.KeyboardInteraction
    var key: KeyboardKeyValue
}
#endif

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
private struct PointerMoveInterpolation: Sendable {
    var id: UInt64
    var inputSourceIndex: UInt32
    var start: IntPointValue
    var end: IntPointValue
    var button: WebKit.MouseButton
    var pointerType: Swift.String
    var startTimeSeconds: Double
    var durationSeconds: Double
    var stepIntervalSeconds: Double
    var lastDispatchedLocation: IntPointValue
    var lastDispatchTimeSeconds: Double
    var lastDeliveredLocation: IntPointValue
}

private enum PendingMouseCompletion: Sendable {
    case stateTransition(runCompletionCount: UInt64, keyframeIndex: Int, stateIndex: Int, nextState: InputSourceStateValue)
    case interpolationStep(runCompletionCount: UInt64, interpolationID: UInt64, location: IntPointValue, isLastMove: Bool)
}

private struct PendingMouseInteraction: Sendable {
    var interaction: WebKit.MouseInteraction
    var button: WebKit.MouseButton
    var location: IntPointValue
    var pointerType: Swift.String
    var completion: PendingMouseCompletion
}
#endif

#if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
private struct ScrollInterpolation: Sendable {
    var id: UInt64
    var inputSourceIndex: UInt32
    var location: IntPointValue
    var totalDelta: IntSizeValue
    var startTimeSeconds: Double
    var durationSeconds: Double
    var stepIntervalSeconds: Double
    var dispatchedDelta: IntSizeValue
    var lastDispatchTimeSeconds: Double
    var deliveredDelta: IntSizeValue
}

private enum PendingWheelCompletion: Sendable {
    case stateTransition(runCompletionCount: UInt64, keyframeIndex: Int, stateIndex: Int, nextState: InputSourceStateValue)
    case interpolationStep(runCompletionCount: UInt64, interpolationID: UInt64, delta: IntSizeValue, isLastStep: Bool)
}

private struct PendingWheelInteraction: Sendable {
    var location: IntPointValue
    var delta: IntSizeValue
    var completion: PendingWheelCompletion
}
#endif

private struct DispatcherState: Sendable {
    var frameIDValue: UInt64?
    var options = RunOptionsValue()
    var keyframes: [KeyFrame] = []
    var keyFrameStartTimeSeconds = 0.0
    var isTransitioningKeyFrame = false
    var runCompletionCount: UInt64 = 0
    var keyframeIndex = 0
    var inputSourceStateIndex = 0
    var nextInterpolationID: UInt64 = 1

    #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
    var pointerMoveInterpolations: [PointerMoveInterpolation] = []
    var pendingMouseInteractions: [PendingMouseInteraction] = []
    var isDispatchingMouseInteraction = false
    #endif

    #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
    var scrollInterpolations: [ScrollInterpolation] = []
    var pendingWheelInteractions: [PendingWheelInteraction] = []
    var isDispatchingWheelInteraction = false
    #endif
}

private struct DispatcherStateTable: Sendable {
    var nextID: UInt64 = 1
    var states: [UInt64: DispatcherState] = [:]
}

private let dispatcherStateTable = Mutex(DispatcherStateTable())

private func clampFloatToInt32(_ value: Float) -> Int32 {
    if value.isNaN {
        return 0
    }
    if value >= Float(Int32.max) {
        return Int32.max
    }
    if value <= Float(Int32.min) {
        return Int32.min
    }
    return Int32(value)
}

private func flooredIntPointValue(x: Float, y: Float) -> IntPointValue {
    IntPointValue(x: clampFloatToInt32(x.rounded(.down)), y: clampFloatToInt32(y.rounded(.down)))
}

private func clampedRoundedInt32(_ value: Double) -> Int32 {
    if value.isNaN {
        return 0
    }
    let rounded = value.rounded(.toNearestOrAwayFromZero)
    if rounded >= Double(Int32.max) {
        return Int32.max
    }
    if rounded <= Double(Int32.min) {
        return Int32.min
    }
    return Int32(rounded)
}

private func currentMonotonicSeconds() -> Double {
    WTF.MonotonicTime.now().secondsSinceEpoch().value()
}

private func currentLocationOfSource(_ state: InputSourceStateValue, options: RunOptionsValue) -> IntPointValue {
    if let location = state.location {
        return location
    }
    if let viewport = options.viewport {
        return viewport.flooredOrigin
    }
    return IntPointValue(x: 0, y: 0)
}

private func pointerTypeForInputSource(_ type: WebKit.SimulatedInputSourceType) -> Swift.String {
    switch type {
    case .Mouse:
        return "mouse"
    case .Touch:
        return "touch"
    case .Pen:
        return "pen"
    case .Null, .Keyboard, .Wheel:
        assertionFailure("Unexpected non-pointer input source type")
        return ""
    @unknown default:
        assertionFailure("Unexpected input source type")
        return ""
    }
}

#if ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
private func touchInteractionForMouseInteraction(_ interaction: WebKit.MouseInteraction) -> WebKit.TouchInteraction? {
    switch interaction {
    case .Down:
        return .TouchDown
    case .Up:
        return .LiftUp
    case .Move:
        return .MoveTo
    case .SingleClick, .DoubleClick:
        assertionFailure("Unsupported touch interaction")
        return nil
    @unknown default:
        assertionFailure("Unexpected mouse interaction")
        return nil
    }
}
#endif

// MARK: - Exported Free / Static Functions

@_expose(Cxx)
@used
func createSimulatedInputDispatcherState() -> UInt64 {
    dispatcherStateTable.withLock { table in
        let id = table.nextID
        table.nextID &+= 1
        table.states[id] = DispatcherState()
        return id
    }
}

@_expose(Cxx)
@used
func destroySimulatedInputDispatcherState(_ stateID: UInt64) {
    dispatcherStateTable.withLock { table in
        _ = table.states.removeValue(forKey: stateID)
    }
}

// https://w3c.github.io/webdriver/#dfn-normalised-key-value
@_expose(Cxx)
@used
func swiftNormalizedVirtualKey(_ key: consuming WebKit.VirtualKey) -> WebKit.VirtualKey {
    switch key {
    case .ControlRight:
        return .Control
    case .ShiftRight:
        return .Shift
    case .AlternateRight:
        return .Alternate
    case .MetaRight:
        return .Meta
    case .CommandRight:
        return .Command
    case .DownArrowRight:
        return .DownArrow
    case .UpArrowRight:
        return .UpArrow
    case .LeftArrowRight:
        return .LeftArrow
    case .RightArrowRight:
        return .RightArrow
    case .PageUpRight:
        return .PageUp
    case .PageDownRight:
        return .PageDown
    case .EndRight:
        return .End
    case .HomeRight:
        return .Home
    case .DeleteRight:
        return .Delete
    case .InsertRight:
        return .Insert
    default:
        return key
    }
}

#if !ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
@_expose(Cxx)
@used
func swiftPressedCharKey(_ length: UInt32, _ first: UInt16, _ second: UInt16) -> UInt32 {
    switch length {
    case 1:
        return UInt32(first)
    case 2:
        if (first & 0xFC00) == 0xD800 && (second & 0xFC00) == 0xDC00 {
            return 0x10000 + ((UInt32(first) - 0xD800) << 10) + (UInt32(second) - 0xDC00)
        }
        return UInt32.max
    default:
        return UInt32.max
    }
}

func pressedCharKeyFromString(_ string: Swift.String) -> UInt32? {
    let utf16 = string.utf16
    var iter = utf16.makeIterator()
    guard let first = iter.next() else {
        return nil
    }
    if let second = iter.next() {
        guard iter.next() == nil else {
            return nil
        }
        let result = swiftPressedCharKey(2, first, second)
        return result == UInt32.max ? nil : result
    }
    return UInt32(first)
}
#endif

@_expose(Cxx)
@used
func swiftEmptyStateFlagsForSourceType(_ type: WebKit.SimulatedInputSourceType) -> UInt8 {
    switch type {
    case .Null, .Keyboard:
        return 0
    case .Wheel:
        return 3
    case .Mouse, .Touch, .Pen:
        return 1
    @unknown default:
        return 0
    }
}

@_expose(Cxx)
@used
func beginSimulatedInputDispatcherRun(
    _ stateID: UInt64,
    _ frameID: UInt64,
    _ options: WebKit.SimulatedInputRunOptions
) {
    let frameIDValue: UInt64? = frameID != 0 ? frameID : nil
    let optionsValue = RunOptionsValue(options)
    dispatcherStateTable.withLock { table in
        table.states[stateID]?.frameIDValue = frameIDValue
        table.states[stateID]?.options = optionsValue
        table.states[stateID]?.keyframes = []
        table.states[stateID]?.keyframeIndex = 0
        table.states[stateID]?.inputSourceStateIndex = 0
    }
}

@_expose(Cxx)
@used
func appendSimulatedInputKeyFrame(_ stateID: UInt64, _ isResetKeyFrame: Bool) {
    dispatcherStateTable.withLock { table in
        table.states[stateID]?.keyframes.append(KeyFrame(states: [], isResetKeyFrame: isResetKeyFrame))
    }
}

@_expose(Cxx)
@used
func appendSimulatedInputKeyFrameEntry(
    _ stateID: UInt64,
    _ inputSourceIndex: UInt32,
    _ state: consuming WebKit.SwiftSimulatedInputSourceState
) {
    let stateValue = InputSourceStateValue(state)
    dispatcherStateTable.withLock { table in
        guard var dispatcherState = table.states[stateID], !dispatcherState.keyframes.isEmpty else {
            return
        }
        dispatcherState.keyframes[dispatcherState.keyframes.count - 1].states
            .append(
                KeyFrameEntry(inputSourceIndex: inputSourceIndex, state: stateValue)
            )
        table.states[stateID] = dispatcherState
    }
}

@_expose(Cxx)
@used
func startSimulatedInputDispatcherRun(_ dispatcher: WebKit.SimulatedInputDispatcher) {
    dispatcher.transitionToNextKeyFrame()
}

// MARK: - SimulatedInputDispatcher @cxx @implementation & State Machine

extension WebKit.SimulatedInputDispatcher {
    private func swiftStateID() -> UInt64 {
        m_swiftStateID
    }

    @cxx
    @implementation
    func cancel(_ error: WebKit.AutomationCommandError) {
        guard isActive() else {
            return
        }

        let errorValue = AutomationErrorValue(error)
        let isTransitioning = dispatcherStateTable.withLock { table in
            table.states[m_swiftStateID]?.isTransitioningKeyFrame ?? false
        }

        if isTransitioning {
            failKeyFrameTransition(errorValue)
            return
        }

        finishDispatching(errorValue)
    }

    @cxx
    @implementation
    func keyFrameTransitionDurationTimerFired() {
        _ = controlTimer(0, -1)
        finishKeyFrameTransitionIfComplete()
    }

    #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
    @cxx
    @implementation
    func pointerMoveInterpolationTimerFired() {
        let stateID = swiftStateID()
        let now = currentMonotonicSeconds()

        struct MoveStep: Sendable {
            let interpolationID: UInt64
            let button: WebKit.MouseButton
            let pointerType: Swift.String
            let location: IntPointValue
        }

        let (runCompletionCount, moves): (UInt64, [MoveStep]) = dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return (0, [])
            }

            var collected: [MoveStep] = []
            for index in state.pointerMoveInterpolations.indices {
                let interpolation = state.pointerMoveInterpolations[index]
                let elapsed = now - interpolation.startTimeSeconds
                let isFinalStep = elapsed >= interpolation.durationSeconds
                if !isFinalStep && (now - interpolation.lastDispatchTimeSeconds) < interpolation.stepIntervalSeconds {
                    continue
                }

                var location = interpolation.end
                if !isFinalStep {
                    let progress = Float(elapsed / interpolation.durationSeconds)
                    let startX = Float(interpolation.start.x)
                    let startY = Float(interpolation.start.y)
                    let dx = Float(interpolation.end.x) - startX
                    let dy = Float(interpolation.end.y) - startY
                    location = flooredIntPointValue(x: startX + dx * progress, y: startY + dy * progress)
                }

                if !isFinalStep && (location == interpolation.lastDispatchedLocation || location == interpolation.end) {
                    continue
                }

                state.pointerMoveInterpolations[index].lastDispatchedLocation = location
                state.pointerMoveInterpolations[index].lastDispatchTimeSeconds = now
                collected.append(
                    MoveStep(
                        interpolationID: interpolation.id,
                        button: interpolation.button,
                        pointerType: interpolation.pointerType,
                        location: location
                    )
                )
            }

            let count = state.runCompletionCount
            table.states[stateID] = state
            return (count, collected)
        }

        if moves.isEmpty {
            _ = controlTimer(1, interpolationStepIntervalSeconds)
            return
        }

        for index in moves.indices {
            let stillSameRun = dispatcherStateTable.withLock { table in
                table.states[stateID]?.runCompletionCount == runCompletionCount
            }
            if !stillSameRun {
                break
            }

            let move = moves[index]
            let isLastMove = index == moves.count - 1
            enqueueMouseInteraction(
                interaction: .Move,
                button: move.button,
                location: move.location,
                pointerType: move.pointerType,
                completion: .interpolationStep(
                    runCompletionCount: runCompletionCount,
                    interpolationID: move.interpolationID,
                    location: move.location,
                    isLastMove: isLastMove
                )
            )
        }
    }
    #endif

    #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
    @cxx
    @implementation
    func scrollInterpolationTimerFired() {
        let stateID = swiftStateID()
        let now = currentMonotonicSeconds()

        struct ScrollStep: Sendable {
            let interpolationID: UInt64
            let location: IntPointValue
            let delta: IntSizeValue
        }

        let (runCompletionCount, steps): (UInt64, [ScrollStep]) = dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return (0, [])
            }

            var collected: [ScrollStep] = []
            for index in state.scrollInterpolations.indices {
                let interpolation = state.scrollInterpolations[index]
                let elapsed = now - interpolation.startTimeSeconds
                let isFinalStep = elapsed >= interpolation.durationSeconds
                if !isFinalStep && (now - interpolation.lastDispatchTimeSeconds) < interpolation.stepIntervalSeconds {
                    continue
                }

                var target = interpolation.totalDelta
                if !isFinalStep {
                    let ratio = elapsed / interpolation.durationSeconds
                    target = IntSizeValue(
                        width: clampedRoundedInt32(ratio * Double(interpolation.totalDelta.width)),
                        height: clampedRoundedInt32(ratio * Double(interpolation.totalDelta.height))
                    )
                }

                let delta = IntSizeValue(
                    width: target.width &- interpolation.dispatchedDelta.width,
                    height: target.height &- interpolation.dispatchedDelta.height
                )
                if delta.isZero || (!isFinalStep && target == interpolation.totalDelta) {
                    continue
                }

                state.scrollInterpolations[index].dispatchedDelta = target
                state.scrollInterpolations[index].lastDispatchTimeSeconds = now
                collected.append(
                    ScrollStep(
                        interpolationID: interpolation.id,
                        location: interpolation.location,
                        delta: delta
                    )
                )
            }

            let count = state.runCompletionCount
            table.states[stateID] = state
            return (count, collected)
        }

        if steps.isEmpty {
            _ = controlTimer(2, interpolationStepIntervalSeconds)
            return
        }

        for index in steps.indices {
            let stillSameRun = dispatcherStateTable.withLock { table in
                table.states[stateID]?.runCompletionCount == runCompletionCount
            }
            if !stillSameRun {
                break
            }

            let step = steps[index]
            let isLastStep = index == steps.count - 1
            enqueueWheelInteraction(
                location: step.location,
                delta: step.delta,
                completion: .interpolationStep(
                    runCompletionCount: runCompletionCount,
                    interpolationID: step.interpolationID,
                    delta: step.delta,
                    isLastStep: isLastStep
                )
            )
        }
    }
    #endif

    // MARK: - Private State Machine Helpers

    fileprivate func transitionToNextKeyFrame() {
        let stateID = swiftStateID()
        let nextAction: Double? = dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return nil
            }
            state.keyframeIndex += 1
            if state.keyframeIndex >= state.keyframes.count {
                table.states[stateID] = state
                return nil
            }
            state.inputSourceStateIndex = 0
            state.isTransitioningKeyFrame = true
            state.keyFrameStartTimeSeconds = currentMonotonicSeconds()
            let maxDuration = state.keyframes[state.keyframeIndex].maximumDurationSeconds()
            table.states[stateID] = state
            return maxDuration
        }

        guard let maximumDuration = nextAction else {
            finishDispatching(nil)
            return
        }

        // The "dispatch tick actions" algorithm (§17.4 Dispatching Actions).
        _ = controlTimer(0, maximumDuration)
        transitionToNextInputSourceState()
    }

    private static func isKeyFrameTransitionComplete(_ state: DispatcherState, timerActive: Bool) -> Bool {
        guard state.keyframeIndex < state.keyframes.count else {
            return true
        }
        if state.inputSourceStateIndex < state.keyframes[state.keyframeIndex].states.count {
            return false
        }
        if timerActive {
            return false
        }
        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
        if !state.pointerMoveInterpolations.isEmpty || state.isDispatchingMouseInteraction || !state.pendingMouseInteractions.isEmpty {
            return false
        }
        #endif
        #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
        if !state.scrollInterpolations.isEmpty || state.isDispatchingWheelInteraction || !state.pendingWheelInteractions.isEmpty {
            return false
        }
        #endif
        return true
    }

    private func finishKeyFrameTransitionIfComplete() {
        let stateID = swiftStateID()
        let timerActive = controlTimer(0, -2)
        let shouldAdvance = dispatcherStateTable.withLock { table -> Bool in
            guard var state = table.states[stateID], state.isTransitioningKeyFrame else {
                return false
            }
            guard Self.isKeyFrameTransitionComplete(state, timerActive: timerActive) else {
                return false
            }
            state.isTransitioningKeyFrame = false
            table.states[stateID] = state
            return true
        }

        if shouldAdvance {
            transitionToNextKeyFrame()
        }
    }

    private func failKeyFrameTransition(_ error: AutomationErrorValue) {
        let stateID = swiftStateID()
        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
        let cancelledInterpolations: [PointerMoveInterpolation]? = dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID], state.isTransitioningKeyFrame else {
                return nil
            }
            state.isTransitioningKeyFrame = false
            let interpolations = state.pointerMoveInterpolations
            state.pointerMoveInterpolations = []
            #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
            state.scrollInterpolations = []
            #endif
            table.states[stateID] = state
            return interpolations
        }

        guard let cancelledInterpolations else {
            return
        }

        // https://w3c.github.io/webdriver/#dfn-perform-a-pointer-move
        for interpolation in cancelledInterpolations {
            if let source = registeredInputSource(interpolation.inputSourceIndex) {
                WebKit.SimulatedInputDispatcher.setInputSourceLocation(source, interpolation.lastDeliveredLocation.cxx)
            }
        }
        #else
        let wasTransitioning = dispatcherStateTable.withLock { table -> Bool in
            guard var state = table.states[stateID], state.isTransitioningKeyFrame else {
                return false
            }
            state.isTransitioningKeyFrame = false
            #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
            state.scrollInterpolations = []
            #endif
            table.states[stateID] = state
            return true
        }

        guard wasTransitioning else {
            return
        }
        #endif

        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
        _ = controlTimer(1, -1)
        #endif
        #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
        _ = controlTimer(2, -1)
        #endif

        finishDispatching(error)
    }

    private func transitionToNextInputSourceState() {
        let stateID = swiftStateID()

        struct TransitionSnapshot: Sendable {
            let runCompletionCount: UInt64
            let keyframeIndex: Int
            let stateIndex: Int
            let inputSourceIndex: UInt32
            let nextState: InputSourceStateValue
            let options: RunOptionsValue
            let frameIDValue: UInt64?
        }

        let snapshot: TransitionSnapshot? = dispatcherStateTable.withLock { table in
            guard let state = table.states[stateID], state.keyframeIndex < state.keyframes.count else {
                return nil
            }
            let keyframe = state.keyframes[state.keyframeIndex]
            guard state.inputSourceStateIndex < keyframe.states.count else {
                return nil
            }
            let entry = keyframe.states[state.inputSourceStateIndex]
            return TransitionSnapshot(
                runCompletionCount: state.runCompletionCount,
                keyframeIndex: state.keyframeIndex,
                stateIndex: state.inputSourceStateIndex,
                inputSourceIndex: entry.inputSourceIndex,
                nextState: entry.state,
                options: state.options,
                frameIDValue: state.frameIDValue
            )
        }

        guard let snapshot, let source = registeredInputSource(snapshot.inputSourceIndex) else {
            finishKeyFrameTransitionIfComplete()
            return
        }

        let runCompletionCount = snapshot.runCompletionCount
        let keyframeIndex = snapshot.keyframeIndex
        let stateIndex = snapshot.stateIndex
        let a = InputSourceStateValue(WebKit.SimulatedInputDispatcher.readInputSourceState(source))
        let b = snapshot.nextState
        let options = snapshot.options

        switch source.type {
        case .Null:
            // The maximum duration is handled at the keyframe level by m_keyFrameTransitionDurationTimer.
            completeInputSourceStateTransition(
                runCompletionCount: runCompletionCount,
                keyframeIndex: keyframeIndex,
                stateIndex: stateIndex,
                updatedState: b,
                error: nil
            )

        case .Mouse, .Touch, .Pen:
            let isTouch = source.type == .Touch
            let pointerType = pointerTypeForInputSource(source.type)
            let defaultOrigin: WebKit.MouseMoveOrigin = isTouch ? .Viewport : .Pointer
            resolveLocation(
                currentLocation: currentLocationOfSource(a, options: options),
                location: b.location,
                origin: b.origin ?? defaultOrigin,
                nodeHandle: b.nodeHandle,
                options: options,
                frameIDValue: snapshot.frameIDValue
            ) { location, error in
                let stillSameRun = dispatcherStateTable.withLock { table in
                    table.states[stateID]?.runCompletionCount == runCompletionCount
                }
                if let error {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: b,
                        error: error
                    )
                    return
                }
                if !stillSameRun {
                    return
                }
                guard let location else {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: b,
                        error: AutomationErrorValue(type: .ElementNotInteractable)
                    )
                    return
                }

                var updatedB = b
                updatedB.location = location

                // The "dispatch a pointer{Down,Up,Move} action" algorithms (§17.4 Dispatching Actions).
                guard let mouseInteraction = updatedB.mouseInteraction else {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: updatedB,
                        error: nil
                    )
                    return
                }

                let stateTransitionIsNoop =
                    a.location == updatedB.location
                    && a.mouseInteraction == updatedB.mouseInteraction
                    && a.pressedMouseButton == updatedB.pressedMouseButton
                if stateTransitionIsNoop {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: updatedB,
                        error: nil
                    )
                    return
                }

                if (isTouch || options.interpolatePointerMoves) && mouseInteraction == .Move && a.location == updatedB.location {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: updatedB,
                        error: nil
                    )
                    return
                }

                let button =
                    (mouseInteraction == .Up && updatedB.pressedMouseButton == nil)
                    ? a.pressedMouseButton
                    : updatedB.pressedMouseButton

                if isTouch {
                    #if ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
                    guard let touchInteraction = touchInteractionForMouseInteraction(mouseInteraction) else {
                        self.completeInputSourceStateTransition(
                            runCompletionCount: runCompletionCount,
                            keyframeIndex: keyframeIndex,
                            stateIndex: stateIndex,
                            updatedState: updatedB,
                            error: nil
                        )
                        return
                    }
                    let durationSeconds: Double = touchInteraction == .MoveTo ? (a.durationSeconds ?? 0.0) : -1.0
                    self.clientSimulateTouchInteraction(
                        touchInteraction,
                        location.cxx,
                        durationSeconds,
                        consuming: .init { cxxError in
                            let errorValue = Optional(fromCxx: cxxError).map(AutomationErrorValue.init)
                            self.completeInputSourceStateTransition(
                                runCompletionCount: runCompletionCount,
                                keyframeIndex: keyframeIndex,
                                stateIndex: stateIndex,
                                updatedState: updatedB,
                                error: errorValue
                            )
                        }
                    )
                    #else
                    preconditionFailure("Touch interactions are not enabled")
                    #endif
                } else {
                    #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
                    if options.interpolatePointerMoves && mouseInteraction == .Move,
                        let duration = updatedB.durationSeconds,
                        duration > 0.0,
                        a.location != updatedB.location
                    {
                        self.startPointerMoveInterpolation(
                            keyframeIndex: keyframeIndex,
                            stateIndex: stateIndex,
                            start: currentLocationOfSource(a, options: options),
                            end: location,
                            button: updatedB.pressedMouseButton ?? WebKit.MouseButton.None,
                            pointerType: pointerType,
                            durationSeconds: duration
                        )
                        self.completeInputSourceStateTransition(
                            runCompletionCount: runCompletionCount,
                            keyframeIndex: keyframeIndex,
                            stateIndex: stateIndex,
                            updatedState: updatedB,
                            error: nil
                        )
                        return
                    }

                    self.enqueueMouseInteraction(
                        interaction: mouseInteraction,
                        button: button ?? WebKit.MouseButton.None,
                        location: location,
                        pointerType: pointerType,
                        completion: .stateTransition(
                            runCompletionCount: runCompletionCount,
                            keyframeIndex: keyframeIndex,
                            stateIndex: stateIndex,
                            nextState: updatedB
                        )
                    )
                    #else
                    preconditionFailure("Mouse interactions are not enabled")
                    #endif
                }
            }

        case .Keyboard:
            #if ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS
            // The "dispatch a key{Down,Up} action" algorithms (§17.4 Dispatching Actions).
            // Character keys are released in reverse order of being pressed, as step 6 of §17.6 requires.
            var interactions: [KeyboardInteractionItem] = []

            for entry in b.pressedVirtualKeys where !a.pressedVirtualKeys.contains(where: { $0.normalizedKey == entry.normalizedKey }) {
                interactions.append(KeyboardInteractionItem(interaction: .KeyPress, key: .virtualKey(entry.rawKey)))
            }

            for charKey in b.pressedCharKeys where !a.pressedCharKeys.contains(charKey) {
                interactions.append(KeyboardInteractionItem(interaction: .KeyPress, key: .charKey(charKey)))
            }

            for charKey in a.pressedCharKeys.reversed() where !b.pressedCharKeys.contains(charKey) {
                interactions.append(KeyboardInteractionItem(interaction: .KeyRelease, key: .charKey(charKey)))
            }

            for entry in a.pressedVirtualKeys where !b.pressedVirtualKeys.contains(where: { $0.normalizedKey == entry.normalizedKey }) {
                interactions.append(KeyboardInteractionItem(interaction: .KeyRelease, key: .virtualKey(entry.rawKey)))
            }

            dispatchKeyboardInteractions(
                interactions,
                nextIndex: 0,
                runCompletionCount: runCompletionCount,
                keyframeIndex: keyframeIndex,
                stateIndex: stateIndex,
                updatedState: b
            )
            #else
            preconditionFailure("Keyboard interactions are not enabled")
            #endif

        case .Wheel:
            #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
            resolveLocation(
                currentLocation: currentLocationOfSource(a, options: options),
                location: b.location,
                origin: b.origin ?? .Viewport,
                nodeHandle: b.nodeHandle,
                options: options,
                frameIDValue: snapshot.frameIDValue
            ) { location, error in
                let stillSameRun = dispatcherStateTable.withLock { table in
                    table.states[stateID]?.runCompletionCount == runCompletionCount
                }
                if let error {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: b,
                        error: error
                    )
                    return
                }
                if !stillSameRun {
                    return
                }
                guard let location else {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: b,
                        error: AutomationErrorValue(type: .ElementNotInteractable)
                    )
                    return
                }

                var updatedB = b
                updatedB.location = location

                let aScrollDelta = a.scrollDelta ?? IntSizeValue(width: 0, height: 0)
                let bScrollDelta = updatedB.scrollDelta ?? IntSizeValue(width: 0, height: 0)
                var usedScrollDelta = bScrollDelta
                if !options.scrollDeltasArePerAction && !aScrollDelta.isZero {
                    usedScrollDelta = IntSizeValue(
                        width: usedScrollDelta.width &- aScrollDelta.width,
                        height: usedScrollDelta.height &- aScrollDelta.height
                    )
                }

                if usedScrollDelta.isZero {
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: updatedB,
                        error: nil
                    )
                    return
                }

                // https://w3c.github.io/webdriver/#dfn-perform-a-scroll
                if options.interpolateScrolls, let duration = updatedB.durationSeconds, duration > 0.0 {
                    self.startScrollInterpolation(
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        location: location,
                        totalDelta: usedScrollDelta,
                        durationSeconds: duration
                    )
                    self.completeInputSourceStateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        updatedState: updatedB,
                        error: nil
                    )
                    return
                }

                self.enqueueWheelInteraction(
                    location: location,
                    delta: usedScrollDelta,
                    completion: .stateTransition(
                        runCompletionCount: runCompletionCount,
                        keyframeIndex: keyframeIndex,
                        stateIndex: stateIndex,
                        nextState: updatedB
                    )
                )
            }
            #else
            preconditionFailure("Wheel interactions are not enabled")
            #endif

        @unknown default:
            preconditionFailure("Unexpected input source type")
        }
    }

    private func completeInputSourceStateTransition(
        runCompletionCount: UInt64,
        keyframeIndex: Int,
        stateIndex: Int,
        updatedState: InputSourceStateValue,
        error: AutomationErrorValue?
    ) {
        let stateID = swiftStateID()
        enum Outcome: Sendable {
            case ignore
            case fail(AutomationErrorValue)
            case advance(UInt32?)
        }

        let outcome: Outcome = dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID], state.runCompletionCount == runCompletionCount else {
                return .ignore
            }
            if let error {
                return .fail(error)
            }

            var sourceIndex: UInt32?
            if keyframeIndex < state.keyframes.count && stateIndex < state.keyframes[keyframeIndex].states.count {
                sourceIndex = state.keyframes[keyframeIndex].states[stateIndex].inputSourceIndex
                state.keyframes[keyframeIndex].states[stateIndex].state = updatedState
            }

            state.inputSourceStateIndex += 1
            table.states[stateID] = state
            return .advance(sourceIndex)
        }

        switch outcome {
        case .ignore:
            return
        case .fail(let error):
            failKeyFrameTransition(error)
        case .advance(let sourceIndex):
            if let sourceIndex, let source = registeredInputSource(sourceIndex) {
                WebKit.SimulatedInputDispatcher.writeInputSourceState(source, updatedState.toCxx())
            }
            transitionToNextInputSourceState()
        }
    }

    private func resolveLocation(
        currentLocation: IntPointValue,
        location: IntPointValue?,
        origin: WebKit.MouseMoveOrigin,
        nodeHandle: Swift.String?,
        options: RunOptionsValue,
        frameIDValue: UInt64?,
        completion: @escaping (IntPointValue?, AutomationErrorValue?) -> Void
    ) {
        guard let location else {
            completion(currentLocation, nil)
            return
        }

        let finishWithViewportCheck: (IntPointValue?, AutomationErrorValue?) -> Void = { destination, error in
            guard error == nil, let destination else {
                completion(destination, error)
                return
            }

            if let viewport = options.viewport {
                // https://w3c.github.io/webdriver/#dfn-perform-a-pointer-move
                let viewportOrigin = viewport.flooredOrigin
                let x = destination.x &- viewportOrigin.x
                let y = destination.y &- viewportOrigin.y
                if x < 0 || Float(x) > viewport.width || y < 0 || Float(y) > viewport.height {
                    completion(nil, AutomationErrorValue(type: .TargetOutOfBounds))
                    return
                }
            }

            completion(destination, nil)
        }

        switch origin {
        case .Viewport:
            // https://w3c.github.io/webdriver/#dfn-get-coordinates-relative-to-an-origin
            var destination = location
            if let viewport = options.viewport {
                destination = destination.moved(by: viewport.flooredOrigin)
            }
            finishWithViewportCheck(destination, nil)

        case .Pointer:
            finishWithViewportCheck(currentLocation.moved(by: location), nil)

        case .Element:
            guard let nodeHandle else {
                finishWithViewportCheck(nil, AutomationErrorValue(type: .ElementNotInteractable))
                return
            }
            clientViewportInViewCenterPointOfElement(
                frameIDValue ?? 0,
                WTF.String(fromUTF8: nodeHandle),
                options.elementOriginHandleKind,
                consuming: .init { result in
                    if let error = Optional(fromCxx: result.error) {
                        finishWithViewportCheck(nil, AutomationErrorValue(error))
                        return
                    }
                    guard let centerPoint = Optional(fromCxx: result.location) else {
                        finishWithViewportCheck(nil, AutomationErrorValue(type: .ElementNotInteractable))
                        return
                    }
                    finishWithViewportCheck(location.moved(by: IntPointValue(centerPoint)), nil)
                }
            )

        @unknown default:
            finishWithViewportCheck(nil, AutomationErrorValue(type: .InternalError))
        }
    }

    #if ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS
    private func dispatchKeyboardInteractions(
        _ interactions: [KeyboardInteractionItem],
        nextIndex: Int,
        runCompletionCount: UInt64,
        keyframeIndex: Int,
        stateIndex: Int,
        updatedState: InputSourceStateValue
    ) {
        if nextIndex == interactions.count {
            completeInputSourceStateTransition(
                runCompletionCount: runCompletionCount,
                keyframeIndex: keyframeIndex,
                stateIndex: stateIndex,
                updatedState: updatedState,
                error: nil
            )
            return
        }

        let item = interactions[nextIndex]
        let stateID = swiftStateID()
        let onReply: (WebKit.OptionalAutomationCommandError) -> Void = { cxxError in
            let stillSameRun = dispatcherStateTable.withLock { table in
                table.states[stateID]?.runCompletionCount == runCompletionCount
            }
            if let cxxError = Optional(fromCxx: cxxError) {
                self.completeInputSourceStateTransition(
                    runCompletionCount: runCompletionCount,
                    keyframeIndex: keyframeIndex,
                    stateIndex: stateIndex,
                    updatedState: updatedState,
                    error: AutomationErrorValue(cxxError)
                )
                return
            }
            if !stillSameRun {
                return
            }
            self.dispatchKeyboardInteractions(
                interactions,
                nextIndex: nextIndex + 1,
                runCompletionCount: runCompletionCount,
                keyframeIndex: keyframeIndex,
                stateIndex: stateIndex,
                updatedState: updatedState
            )
        }

        switch item.key {
        case .virtualKey(let virtualKey):
            clientSimulateVirtualKeyInteraction(item.interaction, virtualKey, consuming: .init(onReply))
        case .charKey(let charKey):
            #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
            clientSimulateCharKeyInteraction(item.interaction, WTF.String(fromUTF8: charKey), consuming: .init(onReply))
            #else
            if let scalar = Unicode.Scalar(charKey) {
                clientSimulateCharKeyInteraction(item.interaction, scalar, consuming: .init(onReply))
            } else {
                onReply(WebKit.OptionalAutomationCommandError())
            }
            #endif
        }
    }
    #endif

    #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
    // https://w3c.github.io/webdriver/#dfn-perform-a-pointer-move
    private func startPointerMoveInterpolation(
        keyframeIndex: Int,
        stateIndex: Int,
        start: IntPointValue,
        end: IntPointValue,
        button: WebKit.MouseButton,
        pointerType: Swift.String,
        durationSeconds: Double
    ) {
        let stateID = swiftStateID()
        let stepInterval = max(interpolationStepIntervalSeconds, durationSeconds / Double(maximumInterpolationSteps))

        let shouldStartTimer = dispatcherStateTable.withLock { table -> Bool in
            guard var state = table.states[stateID],
                keyframeIndex < state.keyframes.count,
                stateIndex < state.keyframes[keyframeIndex].states.count
            else {
                return false
            }

            let wasEmpty = state.pointerMoveInterpolations.isEmpty
            let id = state.nextInterpolationID
            state.nextInterpolationID &+= 1
            let sourceIndex = state.keyframes[keyframeIndex].states[stateIndex].inputSourceIndex
            state.pointerMoveInterpolations.append(
                PointerMoveInterpolation(
                    id: id,
                    inputSourceIndex: sourceIndex,
                    start: start,
                    end: end,
                    button: button,
                    pointerType: pointerType,
                    startTimeSeconds: state.keyFrameStartTimeSeconds,
                    durationSeconds: durationSeconds,
                    stepIntervalSeconds: stepInterval,
                    lastDispatchedLocation: start,
                    lastDispatchTimeSeconds: state.keyFrameStartTimeSeconds,
                    lastDeliveredLocation: start
                )
            )
            table.states[stateID] = state
            return wasEmpty
        }

        if shouldStartTimer {
            _ = controlTimer(1, interpolationStepIntervalSeconds)
        }
    }

    private func enqueueMouseInteraction(
        interaction: WebKit.MouseInteraction,
        button: WebKit.MouseButton,
        location: IntPointValue,
        pointerType: Swift.String,
        completion: PendingMouseCompletion
    ) {
        let stateID = swiftStateID()
        dispatcherStateTable.withLock { table in
            table.states[stateID]?.pendingMouseInteractions
                .append(
                    PendingMouseInteraction(
                        interaction: interaction,
                        button: button,
                        location: location,
                        pointerType: pointerType,
                        completion: completion
                    )
                )
        }
        dispatchNextMouseInteraction()
    }

    private func dispatchNextMouseInteraction() {
        let stateID = swiftStateID()
        let next: (UInt64, PendingMouseInteraction)? = dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID],
                !state.isDispatchingMouseInteraction,
                let first = state.pendingMouseInteractions.first
            else {
                return nil
            }
            state.isDispatchingMouseInteraction = true
            let count = state.runCompletionCount
            table.states[stateID] = state
            return (count, first)
        }

        guard let (runCompletionCount, pending) = next else {
            return
        }

        clientSimulateMouseInteraction(
            pending.interaction,
            pending.button,
            pending.location.cxx,
            WTF.String(fromUTF8: pending.pointerType),
            consuming: .init { cxxError in
                let completed: PendingMouseInteraction? = dispatcherStateTable.withLock { table in
                    guard var state = table.states[stateID], state.runCompletionCount == runCompletionCount else {
                        return nil
                    }
                    state.isDispatchingMouseInteraction = false
                    guard !state.pendingMouseInteractions.isEmpty else {
                        table.states[stateID] = state
                        return nil
                    }
                    let first = state.pendingMouseInteractions.removeFirst()
                    table.states[stateID] = state
                    return first
                }

                guard let completed else {
                    return
                }

                let errorValue = Optional(fromCxx: cxxError).map(AutomationErrorValue.init)
                self.handleMouseInteractionCompleted(completed.completion, error: errorValue)
                self.dispatchNextMouseInteraction()
            }
        )
    }

    private func handleMouseInteractionCompleted(_ completion: PendingMouseCompletion, error: AutomationErrorValue?) {
        switch completion {
        case .stateTransition(let runCompletionCount, let keyframeIndex, let stateIndex, let nextState):
            completeInputSourceStateTransition(
                runCompletionCount: runCompletionCount,
                keyframeIndex: keyframeIndex,
                stateIndex: stateIndex,
                updatedState: nextState,
                error: error
            )

        case .interpolationStep(let runCompletionCount, let interpolationID, let location, let isLastMove):
            let stateID = swiftStateID()
            enum NextStep {
                case ignore
                case fail(AutomationErrorValue)
                case restartTimer
                case finishIfComplete
            }

            let nextStep: NextStep = dispatcherStateTable.withLock { table in
                guard var state = table.states[stateID], state.runCompletionCount == runCompletionCount else {
                    return .ignore
                }
                if let error {
                    return .fail(error)
                }

                if let index = state.pointerMoveInterpolations.firstIndex(where: { $0.id == interpolationID }) {
                    state.pointerMoveInterpolations[index].lastDeliveredLocation = location
                }

                if !isLastMove {
                    table.states[stateID] = state
                    return .ignore
                }

                state.pointerMoveInterpolations.removeAll { $0.lastDeliveredLocation == $0.end }
                let hasRemaining = !state.pointerMoveInterpolations.isEmpty
                table.states[stateID] = state
                return hasRemaining ? .restartTimer : .finishIfComplete
            }

            switch nextStep {
            case .ignore:
                return
            case .fail(let error):
                failKeyFrameTransition(error)
            case .restartTimer:
                _ = controlTimer(1, interpolationStepIntervalSeconds)
            case .finishIfComplete:
                finishKeyFrameTransitionIfComplete()
            }
        }
    }
    #endif

    #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
    private func startScrollInterpolation(
        keyframeIndex: Int,
        stateIndex: Int,
        location: IntPointValue,
        totalDelta: IntSizeValue,
        durationSeconds: Double
    ) {
        let stateID = swiftStateID()
        let stepInterval = max(interpolationStepIntervalSeconds, durationSeconds / Double(maximumInterpolationSteps))

        let shouldStartTimer = dispatcherStateTable.withLock { table -> Bool in
            guard var state = table.states[stateID],
                keyframeIndex < state.keyframes.count,
                stateIndex < state.keyframes[keyframeIndex].states.count
            else {
                return false
            }

            let wasEmpty = state.scrollInterpolations.isEmpty
            let id = state.nextInterpolationID
            state.nextInterpolationID &+= 1
            let sourceIndex = state.keyframes[keyframeIndex].states[stateIndex].inputSourceIndex
            state.scrollInterpolations.append(
                ScrollInterpolation(
                    id: id,
                    inputSourceIndex: sourceIndex,
                    location: location,
                    totalDelta: totalDelta,
                    startTimeSeconds: state.keyFrameStartTimeSeconds,
                    durationSeconds: durationSeconds,
                    stepIntervalSeconds: stepInterval,
                    dispatchedDelta: IntSizeValue(width: 0, height: 0),
                    lastDispatchTimeSeconds: state.keyFrameStartTimeSeconds,
                    deliveredDelta: IntSizeValue(width: 0, height: 0)
                )
            )
            table.states[stateID] = state
            return wasEmpty
        }

        if shouldStartTimer {
            _ = controlTimer(2, interpolationStepIntervalSeconds)
        }
    }

    private func enqueueWheelInteraction(
        location: IntPointValue,
        delta: IntSizeValue,
        completion: PendingWheelCompletion
    ) {
        let stateID = swiftStateID()
        dispatcherStateTable.withLock { table in
            table.states[stateID]?.pendingWheelInteractions
                .append(
                    PendingWheelInteraction(location: location, delta: delta, completion: completion)
                )
        }
        dispatchNextWheelInteraction()
    }

    private func dispatchNextWheelInteraction() {
        let stateID = swiftStateID()
        let next: (UInt64, PendingWheelInteraction)? = dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID],
                !state.isDispatchingWheelInteraction,
                let first = state.pendingWheelInteractions.first
            else {
                return nil
            }
            state.isDispatchingWheelInteraction = true
            let count = state.runCompletionCount
            table.states[stateID] = state
            return (count, first)
        }

        guard let (runCompletionCount, pending) = next else {
            return
        }

        clientSimulateWheelInteraction(
            pending.location.cxx,
            pending.delta.cxx,
            consuming: .init { cxxError in
                let completed: PendingWheelInteraction? = dispatcherStateTable.withLock { table in
                    guard var state = table.states[stateID], state.runCompletionCount == runCompletionCount else {
                        return nil
                    }
                    state.isDispatchingWheelInteraction = false
                    guard !state.pendingWheelInteractions.isEmpty else {
                        table.states[stateID] = state
                        return nil
                    }
                    let first = state.pendingWheelInteractions.removeFirst()
                    table.states[stateID] = state
                    return first
                }

                guard let completed else {
                    return
                }

                let errorValue = Optional(fromCxx: cxxError).map(AutomationErrorValue.init)
                self.handleWheelInteractionCompleted(completed.completion, error: errorValue)
                self.dispatchNextWheelInteraction()
            }
        )
    }

    private func handleWheelInteractionCompleted(_ completion: PendingWheelCompletion, error: AutomationErrorValue?) {
        switch completion {
        case .stateTransition(let runCompletionCount, let keyframeIndex, let stateIndex, let nextState):
            completeInputSourceStateTransition(
                runCompletionCount: runCompletionCount,
                keyframeIndex: keyframeIndex,
                stateIndex: stateIndex,
                updatedState: nextState,
                error: error
            )

        case .interpolationStep(let runCompletionCount, let interpolationID, let delta, let isLastStep):
            let stateID = swiftStateID()
            enum NextStep {
                case ignore
                case fail(AutomationErrorValue)
                case restartTimer
                case finishIfComplete
            }

            let nextStep: NextStep = dispatcherStateTable.withLock { table in
                guard var state = table.states[stateID], state.runCompletionCount == runCompletionCount else {
                    return .ignore
                }
                if let error {
                    return .fail(error)
                }

                if let index = state.scrollInterpolations.firstIndex(where: { $0.id == interpolationID }) {
                    let current = state.scrollInterpolations[index].deliveredDelta
                    state.scrollInterpolations[index].deliveredDelta = IntSizeValue(
                        width: current.width &+ delta.width,
                        height: current.height &+ delta.height
                    )
                }

                if !isLastStep {
                    table.states[stateID] = state
                    return .ignore
                }

                state.scrollInterpolations.removeAll { $0.deliveredDelta == $0.totalDelta }
                let hasRemaining = !state.scrollInterpolations.isEmpty
                table.states[stateID] = state
                return hasRemaining ? .restartTimer : .finishIfComplete
            }

            switch nextStep {
            case .ignore:
                return
            case .fail(let error):
                failKeyFrameTransition(error)
            case .restartTimer:
                _ = controlTimer(2, interpolationStepIntervalSeconds)
            case .finishIfComplete:
                finishKeyFrameTransitionIfComplete()
            }
        }
    }
    #endif

    private func finishDispatching(_ error: AutomationErrorValue?) {
        guard isActive() else {
            return
        }

        _ = controlTimer(0, -1)
        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
        _ = controlTimer(1, -1)
        #endif
        #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
        _ = controlTimer(2, -1)
        #endif

        let stateID = swiftStateID()
        dispatcherStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return
            }
            state.frameIDValue = nil
            state.options = RunOptionsValue()
            state.keyframes = []
            state.isTransitioningKeyFrame = false
            state.runCompletionCount &+= 1
            state.keyframeIndex = 0
            state.inputSourceStateIndex = 0
            #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
            state.pointerMoveInterpolations = []
            state.pendingMouseInteractions = []
            state.isDispatchingMouseInteraction = false
            #endif
            #if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
            state.scrollInterpolations = []
            state.pendingWheelInteractions = []
            state.isDispatchingWheelInteraction = false
            #endif
            table.states[stateID] = state
        }

        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
        // It is unclear if this is desirable; see
        // https://github.com/w3c/webdriver/issues/1772 for ongoing discussion:
        clientClearDoubleClicks()
        #endif

        let cxxError = error.map { WebKit.OptionalAutomationCommandError($0.cxx) } ?? WebKit.OptionalAutomationCommandError()
        invokeRunCompletionHandler(cxxError)
    }
}

#endif
