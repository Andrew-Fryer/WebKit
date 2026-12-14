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

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private let maxSafeInteger = 9_007_199_254_740_991.0

private enum SourceType {
    case none
    case key
    case pointer
    case wheel
}

private enum PointerType {
    case mouse
    case pen
    case touch
}

private enum ActionType {
    case pause
    case keyDown
    case keyUp
    case pointerDown
    case pointerUp
    case pointerMove
    case pointerCancel
    case scroll
}

private enum OriginType {
    case viewport
    case pointer
    case element
}

private struct PointerProperties {
    var width: UInt64?
    var height: UInt64?
    var pressure: Double?
    var tangentialPressure: Double?
    var tiltX: Int32?
    var tiltY: Int32?
    var twist: Int32?
    var altitudeAngle: Double?
    var azimuthAngle: Double?
}

// One action object from the spec (https://w3c.github.io/webdriver/#dfn-action-object).
private struct BidiAction {
    var id: Swift.String = ""
    var sourceType: SourceType = .none
    var pointerType: PointerType = .mouse
    var type: ActionType = .pause
    var duration: UInt64?
    var value: Swift.String = "" // keyDown / keyUp: a single grapheme cluster.
    var button: UInt64 = 0
    var x: Double = 0
    var y: Double = 0
    var deltaX: Int64 = 0
    var deltaY: Int64 = 0
    var origin: OriginType = .viewport
    var originSharedID: Swift.String = "" // Only for OriginType.element.
    var properties = PointerProperties()
}

private struct BidiSource {
    var type: SourceType
    var pointerType: PointerType = .mouse
}

// https://w3c.github.io/webdriver/#dfn-actions-queue
private final class BidiInputActionsQueue {
    private var commands: [(@escaping () -> Void) -> Void] = []
    private var isRunningCommand = false
    private var isPumpingCommands = false
    private var shouldPumpAgain = false

    func enqueue(_ command: @escaping (@escaping () -> Void) -> Void) {
        commands.append(command)
        if !isRunningCommand {
            runNextCommand()
        }
    }

    private func runNextCommand() {
        if isPumpingCommands {
            shouldPumpAgain = true
            return
        }

        isPumpingCommands = true
        repeat {
            shouldPumpAgain = false
            if commands.isEmpty {
                isRunningCommand = false
                break
            }

            isRunningCommand = true
            let command = commands.removeFirst()
            command { [weak self] in
                self?.runNextCommand()
            }
        } while shouldPumpAgain
        isPumpingCommands = false
    }
}

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
private func simulatedSourceType(for source: BidiSource) -> WebKit.SimulatedInputSourceType {
    var type: WebKit.SimulatedInputSourceType
    switch source.type {
    case .none:
        type = .Null
    case .key:
        type = .Keyboard
    case .wheel:
        type = .Wheel
    case .pointer:
        switch source.pointerType {
        case .mouse:
            type = .Mouse
        case .pen:
            type = .Pen
        case .touch:
            type = .Touch
        }
    }

    // FIXME: Remove the platform-exclusive WEBDRIVER_*_INTERACTIONS guards and input source aliasing. <https://webkit.org/b/327296>
    #if !ENABLE_WEBDRIVER_MOUSE_INTERACTIONS && ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
    if type == .Mouse || type == .Pen {
        type = .Touch
    }
    #elseif ENABLE_WEBDRIVER_MOUSE_INTERACTIONS && !ENABLE_WEBDRIVER_TOUCH_INTERACTIONS
    if type == .Touch {
        type = .Mouse
    }
    #endif

    return type
}
#endif

// https://w3c.github.io/webdriver/#dfn-input-state — one per (session, top-level traversable).
private final class BidiInputState {
    private var inputStateMap: [Swift.String: BidiSource] = [:]
    #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
    var simulatedSources: [Swift.String: WebKit.BidiInputAgentSupport.InputSourceRefPtr] = [:]
    #endif
    // https://w3c.github.io/webdriver/#dfn-input-cancel-list
    var inputCancelList: [BidiAction] = []
    let actionsQueue = BidiInputActionsQueue()

    func find(_ id: Swift.String) -> BidiSource? {
        inputStateMap[id]
    }

    func add(_ id: Swift.String, source: BidiSource) {
        inputStateMap[id] = source
    }

    #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
    func simulatedSource(for action: BidiAction) -> WebKit.BidiInputAgentSupport.InputSourceRefPtr {
        let source: BidiSource
        if let existing = find(action.id) {
            source = existing
        } else {
            let created = BidiSource(type: action.sourceType, pointerType: action.pointerType)
            add(action.id, source: created)
            source = created
        }

        if let existingSimulated = simulatedSources[action.id] {
            return existingSimulated
        }

        let createdSimulated = WebKit.BidiInputAgentSupport.createSimulatedInputSource(simulatedSourceType(for: source))
        simulatedSources[action.id] = createdSimulated
        return createdSimulated
    }
    #endif

    func reset() {
        inputStateMap.removeAll()
        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
        simulatedSources.removeAll()
        #endif
        inputCancelList.removeAll()
    }
}

// MARK: - JSON Parsing & Action Validation

private func jsonArrayBase(_ array: WTF.JSONImpl.Array) -> WTF.JSONImpl.ArrayBase {
    array
}

private func jsonNumberValue(_ value: WTF.JSONImpl.Value) -> Double? {
    let type = value.type()
    guard type == .Double || type == .Integer else {
        return nil
    }
    var number = 0.0
    return value.asDouble(&number) ? number : nil
}

private func jsonIntegerValue(_ value: WTF.JSONImpl.Value, minimum: Double, maximum: Double) -> Double? {
    guard let number = jsonNumberValue(value), number.rounded(.towardZero) == number, number >= minimum, number <= maximum else {
        return nil
    }
    return number
}

private enum PropertyParseResult<T> {
    case absent
    case value(T)
    case error(Swift.String)
}

private func optionalUnsigned(
    _ object: WTF.JSONImpl.Object,
    name: Swift.String,
    maximum: Double = maxSafeInteger
) -> PropertyParseResult<UInt64> {
    guard let value = object.getValue(WTF.String(fromUTF8: name)).get() else {
        return .absent
    }
    guard let integer = jsonIntegerValue(value, minimum: 0, maximum: maximum) else {
        return .error("'\(name)' must be an integer between 0 and \(Int64(maximum))")
    }
    return .value(UInt64(integer))
}

private func optionalNumberInRange(
    _ object: WTF.JSONImpl.Object,
    name: Swift.String,
    minimum: Double,
    maximum: Double
) -> PropertyParseResult<Double> {
    guard let value = object.getValue(WTF.String(fromUTF8: name)).get() else {
        return .absent
    }
    guard let number = jsonNumberValue(value), number >= minimum, number <= maximum else {
        return .error("'\(name)' must be a number in range")
    }
    return .value(number)
}

private func optionalIntegerInRange(
    _ object: WTF.JSONImpl.Object,
    name: Swift.String,
    minimum: Int32,
    maximum: Int32
) -> PropertyParseResult<Int32> {
    guard let value = object.getValue(WTF.String(fromUTF8: name)).get() else {
        return .absent
    }
    guard let integer = jsonIntegerValue(value, minimum: Double(minimum), maximum: Double(maximum)) else {
        return .error("'\(name)' must be an integer in range")
    }
    return .value(Int32(integer))
}

// https://w3c.github.io/webdriver/#dfn-process-a-pause-action
private func processPauseAction(_ item: WTF.JSONImpl.Object, action: inout BidiAction) -> Swift.String? {
    switch optionalUnsigned(item, name: "duration") {
    case .absent:
        action.duration = nil
        return nil
    case .value(let duration):
        action.duration = duration
        return nil
    case .error(let message):
        return message
    }
}

private func isSingleGraphemeCluster(_ string: WTF.String) -> Bool {
    if string.isEmpty() {
        return false
    }
    return WebKit.BidiInputAgentSupport.numGraphemeClusters(string) == 1
}

// input.ElementOrigin (BiDi §7.9.2.1): { type: "element", element: script.SharedReference }.
private func elementOriginSharedID(_ origin: WTF.JSONImpl.Value) -> Swift.String? {
    guard let object = origin.asObject().get() else {
        return nil
    }
    guard object.getString(WTF.String(fromUTF8: "type")).description == "element" else {
        return nil
    }
    guard let element = object.getObject(WTF.String(fromUTF8: "element")).get() else {
        return nil
    }

    var sharedID = WTF.String()
    if let sharedIDValue = element.getValue(WTF.String(fromUTF8: "sharedId")).get() {
        guard sharedIDValue.asString(&sharedID) else {
            return nil
        }
    }
    if let handleValue = element.getValue(WTF.String(fromUTF8: "handle")).get() {
        var handle = WTF.String()
        guard handleValue.asString(&handle) else {
            return nil
        }
    }
    guard !sharedID.isNull() else {
        return nil
    }
    return sharedID.description
}

private func processOrigin(_ item: WTF.JSONImpl.Object, action: inout BidiAction, allowPointerOrigin: Bool) -> Swift.String? {
    guard let origin = item.getValue(WTF.String(fromUTF8: "origin")).get() else {
        action.origin = .viewport
        return nil
    }

    if origin.type() == .String {
        var originString = WTF.String()
        _ = origin.asString(&originString)
        let string = originString.description
        if string == "viewport" {
            action.origin = .viewport
            return nil
        }
        if string == "pointer" && allowPointerOrigin {
            action.origin = .pointer
            return nil
        }
        return "'origin' must be 'viewport', 'pointer', or an input.ElementOrigin"
    }

    guard let sharedID = elementOriginSharedID(origin) else {
        return "'origin' is not a valid input.ElementOrigin"
    }
    action.origin = .element
    action.originSharedID = sharedID
    return nil
}

// https://w3c.github.io/webdriver/#dfn-process-a-pointer-move-action
// The classic spec validates each property independently.
private func processPointerProperties(_ item: WTF.JSONImpl.Object, action: inout BidiAction) -> Swift.String? {
    switch optionalUnsigned(item, name: "width") {
    case .absent:
        action.properties.width = nil
    case .value(let value):
        action.properties.width = value
    case .error(let message):
        return message
    }

    switch optionalUnsigned(item, name: "height") {
    case .absent:
        action.properties.height = nil
    case .value(let value):
        action.properties.height = value
    case .error(let message):
        return message
    }

    switch optionalNumberInRange(item, name: "pressure", minimum: 0, maximum: 1) {
    case .absent:
        action.properties.pressure = nil
    case .value(let value):
        action.properties.pressure = value
    case .error(let message):
        return message
    }

    switch optionalNumberInRange(item, name: "tangentialPressure", minimum: -1, maximum: 1) {
    case .absent:
        action.properties.tangentialPressure = nil
    case .value(let value):
        action.properties.tangentialPressure = value
    case .error(let message):
        return message
    }

    switch optionalIntegerInRange(item, name: "tiltX", minimum: -90, maximum: 90) {
    case .absent:
        action.properties.tiltX = nil
    case .value(let value):
        action.properties.tiltX = value
    case .error(let message):
        return message
    }

    switch optionalIntegerInRange(item, name: "tiltY", minimum: -90, maximum: 90) {
    case .absent:
        action.properties.tiltY = nil
    case .value(let value):
        action.properties.tiltY = value
    case .error(let message):
        return message
    }

    switch optionalIntegerInRange(item, name: "twist", minimum: 0, maximum: 359) {
    case .absent:
        action.properties.twist = nil
    case .value(let value):
        action.properties.twist = value
    case .error(let message):
        return message
    }

    switch optionalNumberInRange(item, name: "altitudeAngle", minimum: 0, maximum: Double.pi / 2) {
    case .absent:
        action.properties.altitudeAngle = nil
    case .value(let value):
        action.properties.altitudeAngle = value
    case .error(let message):
        return message
    }

    switch optionalNumberInRange(item, name: "azimuthAngle", minimum: 0, maximum: 2 * Double.pi) {
    case .absent:
        action.properties.azimuthAngle = nil
    case .value(let value):
        action.properties.azimuthAngle = value
    case .error(let message):
        return message
    }

    return nil
}

private func processButton(_ item: WTF.JSONImpl.Object, action: inout BidiAction) -> Swift.String? {
    guard let value = item.getValue(WTF.String(fromUTF8: "button")).get(),
        let button = jsonIntegerValue(value, minimum: 0, maximum: maxSafeInteger)
    else {
        return "'button' must be an integer between 0 and 2^53-1"
    }
    action.button = UInt64(button)
    return nil
}

private func processPointerAction(_ item: WTF.JSONImpl.Object, action: inout BidiAction) -> Swift.String? {
    let subtype = item.getString(WTF.String(fromUTF8: "type")).description
    if subtype == "pause" {
        action.type = .pause
        return processPauseAction(item, action: &action)
    }

    if subtype == "pointerDown" || subtype == "pointerUp" {
        action.type = subtype == "pointerDown" ? .pointerDown : .pointerUp
        if let error = processButton(item, action: &action) {
            return error
        }
        return processPointerProperties(item, action: &action)
    }

    if subtype == "pointerMove" {
        action.type = .pointerMove

        switch optionalUnsigned(item, name: "duration") {
        case .absent:
            action.duration = nil
        case .value(let duration):
            action.duration = duration
        case .error(let message):
            return message
        }

        if let error = processOrigin(item, action: &action, allowPointerOrigin: true) {
            return error
        }

        guard let xValue = item.getValue(WTF.String(fromUTF8: "x")).get(),
            let yValue = item.getValue(WTF.String(fromUTF8: "y")).get(),
            let xNumber = jsonNumberValue(xValue),
            let yNumber = jsonNumberValue(yValue)
        else {
            return "'x' and 'y' must be numbers"
        }
        action.x = xNumber
        action.y = yNumber

        return processPointerProperties(item, action: &action)
    }

    if subtype == "pointerCancel" {
        action.type = .pointerCancel
        return nil
    }

    return "Unknown pointer action type"
}

private func processWheelAction(_ item: WTF.JSONImpl.Object, action: inout BidiAction) -> Swift.String? {
    let subtype = item.getString(WTF.String(fromUTF8: "type")).description
    if subtype == "pause" {
        action.type = .pause
        return processPauseAction(item, action: &action)
    }

    guard subtype == "scroll" else {
        return "Unknown wheel action type"
    }

    action.type = .scroll

    switch optionalUnsigned(item, name: "duration") {
    case .absent:
        action.duration = nil
    case .value(let duration):
        action.duration = duration
    case .error(let message):
        return message
    }

    // Wheel sources only support "viewport" or an element origin; "pointer" is rejected.
    if let error = processOrigin(item, action: &action, allowPointerOrigin: false) {
        return error
    }

    func integerProperty(_ name: Swift.String) -> Int64? {
        guard let value = item.getValue(WTF.String(fromUTF8: name)).get(),
            let integer = jsonIntegerValue(value, minimum: -maxSafeInteger, maximum: maxSafeInteger)
        else {
            return nil
        }
        return Int64(integer)
    }

    guard let x = integerProperty("x"),
        let y = integerProperty("y"),
        let deltaX = integerProperty("deltaX"),
        let deltaY = integerProperty("deltaY")
    else {
        return "'x', 'y', 'deltaX' and 'deltaY' must be integers"
    }

    action.x = Double(x)
    action.y = Double(y)
    action.deltaX = deltaX
    action.deltaY = deltaY
    return nil
}

private func processKeyAction(_ item: WTF.JSONImpl.Object, action: inout BidiAction) -> Swift.String? {
    let subtype = item.getString(WTF.String(fromUTF8: "type")).description
    if subtype == "pause" {
        action.type = .pause
        return processPauseAction(item, action: &action)
    }

    guard subtype == "keyDown" || subtype == "keyUp" else {
        return "Unknown key action type"
    }

    action.type = subtype == "keyDown" ? .keyDown : .keyUp

    // The spec currently leaves open whether "value" must be a single Unicode code point or a
    // single grapheme cluster (open editorial issue on dfn-process-a-key-action). We follow the
    // grapheme-cluster interpretation already used for classic Automation.
    guard let value = item.getValue(WTF.String(fromUTF8: "value")).get(), value.type() == .String else {
        return "'value' must be a single grapheme cluster"
    }
    var valueString = WTF.String()
    guard value.asString(&valueString), isSingleGraphemeCluster(valueString) else {
        return "'value' must be a single grapheme cluster"
    }

    action.value = valueString.description
    return nil
}

private func processNullAction(_ item: WTF.JSONImpl.Object, action: inout BidiAction) -> Swift.String? {
    guard item.getString(WTF.String(fromUTF8: "type")).description == "pause" else {
        return "Null input sources only support 'pause'"
    }
    action.type = .pause
    return processPauseAction(item, action: &action)
}

private struct BidiInputError: Error, ExpressibleByStringLiteral, CustomStringConvertible {
    let message: Swift.String
    var description: Swift.String { message }
    init(stringLiteral value: Swift.String) { message = value }
    init(_ value: Swift.String) { message = value }
}

// https://w3c.github.io/webdriver/#dfn-process-an-input-source-action-sequence
private func processInputSourceActionSequence(
    state: BidiInputState,
    sequenceValue: WTF.JSONImpl.Value
) -> Result<[BidiAction], BidiInputError> {
    guard let sequence = sequenceValue.asObject().get() else {
        return .failure("Each input source must be an object")
    }

    guard let typeValue = sequence.getValue(WTF.String(fromUTF8: "type")).get(), typeValue.type() == .String else {
        return .failure("'type' must be a string")
    }
    var rawTypeString = WTF.String()
    _ = typeValue.asString(&rawTypeString)
    let type: SourceType
    switch rawTypeString.description {
    case "none":
        type = .none
    case "key":
        type = .key
    case "pointer":
        type = .pointer
    case "wheel":
        type = .wheel
    default:
        return .failure("'type' must be one of 'none', 'key', 'pointer', 'wheel'")
    }

    guard let idValue = sequence.getValue(WTF.String(fromUTF8: "id")).get(), idValue.type() == .String else {
        return .failure("'id' must be a string")
    }
    var rawID = WTF.String()
    _ = idValue.asString(&rawID)
    let id = rawID.description

    var pointerType: PointerType = .mouse
    if type == .pointer {
        // https://w3c.github.io/webdriver/#dfn-process-pointer-parameters
        if let parameters = sequence.getValue(WTF.String(fromUTF8: "parameters")).get() {
            guard let parametersObject = parameters.asObject().get() else {
                return .failure("'parameters' must be an object")
            }

            if let pointerTypeValue = parametersObject.getValue(WTF.String(fromUTF8: "pointerType")).get() {
                guard pointerTypeValue.type() == .String else {
                    return .failure("'pointerType' must be a string")
                }
                var rawPointerType = WTF.String()
                _ = pointerTypeValue.asString(&rawPointerType)
                switch rawPointerType.description {
                case "mouse":
                    pointerType = .mouse
                case "pen":
                    pointerType = .pen
                case "touch":
                    pointerType = .touch
                default:
                    return .failure("'pointerType' must be 'mouse', 'pen' or 'touch'")
                }
            }
        }
    }

    // https://w3c.github.io/webdriver/#dfn-get-or-create-an-input-source
    if let existing = state.find(id) {
        if existing.type != type {
            return .failure("An input source with this id already exists with a different type")
        }
        if type == .pointer && existing.pointerType != pointerType {
            return .failure("A pointer input source with this id already exists with a different pointerType")
        }
    } else {
        state.add(id, source: BidiSource(type: type, pointerType: pointerType))
    }

    guard let actionsValue = sequence.getValue(WTF.String(fromUTF8: "actions")).get(),
        let actionItems = actionsValue.asArray().get()
    else {
        return .failure("'actions' must be an array")
    }

    let actionItemsBase = jsonArrayBase(actionItems)
    var actions: [BidiAction] = []
    actions.reserveCapacity(actionItemsBase.length())

    for index in 0..<actionItemsBase.length() {
        guard let actionItem = actionItemsBase.get(index).ptr().asObject().get() else {
            return .failure("Each action must be an object")
        }

        var action = BidiAction(id: id, sourceType: type, pointerType: pointerType)
        let error: Swift.String?
        switch type {
        case .none:
            error = processNullAction(actionItem, action: &action)
        case .key:
            error = processKeyAction(actionItem, action: &action)
        case .pointer:
            error = processPointerAction(actionItem, action: &action)
        case .wheel:
            error = processWheelAction(actionItem, action: &action)
        }
        if let error {
            return .failure(BidiInputError(error))
        }

        actions.append(action)
    }

    return .success(actions)
}

private func extractActionSequence(
    state: BidiInputState,
    actions: WTF.JSONImpl.Array
) -> Result<[[BidiAction]], BidiInputError> {
    let actionsBase = jsonArrayBase(actions)
    var actionsByTick: [[BidiAction]] = []

    for index in 0..<actionsBase.length() {
        let sequenceValue = actionsBase.get(index).ptr()
        switch processInputSourceActionSequence(state: state, sequenceValue: sequenceValue) {
        case .failure(let error):
            return .failure(error)
        case .success(let sourceActions):
            for tickIndex in sourceActions.indices {
                if actionsByTick.count <= tickIndex {
                    actionsByTick.append([])
                }
                actionsByTick[tickIndex].append(sourceActions[tickIndex])
            }
        }
    }

    return .success(actionsByTick)
}

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS

// MARK: - Key / Button Mapping & Keyframe Translation

// https://w3c.github.io/webdriver/#keyboard-actions
private func virtualKeyForKeyValue(_ value: Swift.String) -> WebKit.VirtualKey? {
    let utf16 = value.utf16
    guard utf16.count == 1, let codeUnit = utf16.first else {
        return nil
    }

    switch codeUnit {
    case 0xE001:
        return .Cancel
    case 0xE002:
        return .Help
    case 0xE003:
        return .Backspace
    case 0xE004:
        return .Tab
    case 0xE005:
        return .Clear
    case 0xE006:
        return .Return
    case 0xE007:
        return .Enter
    case 0xE008:
        return .Shift
    case 0xE050:
        return .ShiftRight
    case 0xE009:
        return .Control
    case 0xE051:
        return .ControlRight
    case 0xE00A:
        return .Alternate
    case 0xE052:
        return .AlternateRight
    case 0xE00B:
        return .Pause
    case 0xE00C:
        return .Escape
    case 0xE00D:
        return .Space
    case 0xE00E:
        return .PageUp
    case 0xE054:
        return .PageUpRight
    case 0xE00F:
        return .PageDown
    case 0xE055:
        return .PageDownRight
    case 0xE010:
        return .End
    case 0xE056:
        return .EndRight
    case 0xE011:
        return .Home
    case 0xE057:
        return .HomeRight
    case 0xE012:
        return .LeftArrow
    case 0xE058:
        return .LeftArrowRight
    case 0xE013:
        return .UpArrow
    case 0xE059:
        return .UpArrowRight
    case 0xE014:
        return .RightArrow
    case 0xE05A:
        return .RightArrowRight
    case 0xE015:
        return .DownArrow
    case 0xE05B:
        return .DownArrowRight
    case 0xE016:
        return .Insert
    case 0xE05C:
        return .InsertRight
    case 0xE017:
        return .Delete
    case 0xE05D:
        return .DeleteRight
    case 0xE018:
        return .Semicolon
    case 0xE019:
        return .Equals
    case 0xE01A:
        return .NumberPad0
    case 0xE01B:
        return .NumberPad1
    case 0xE01C:
        return .NumberPad2
    case 0xE01D:
        return .NumberPad3
    case 0xE01E:
        return .NumberPad4
    case 0xE01F:
        return .NumberPad5
    case 0xE020:
        return .NumberPad6
    case 0xE021:
        return .NumberPad7
    case 0xE022:
        return .NumberPad8
    case 0xE023:
        return .NumberPad9
    case 0xE024:
        return .NumberPadMultiply
    case 0xE025:
        return .NumberPadAdd
    case 0xE026:
        return .NumberPadSeparator
    case 0xE027:
        return .NumberPadSubtract
    case 0xE028:
        return .NumberPadDecimal
    case 0xE029:
        return .NumberPadDivide
    case 0xE031:
        return .Function1
    case 0xE032:
        return .Function2
    case 0xE033:
        return .Function3
    case 0xE034:
        return .Function4
    case 0xE035:
        return .Function5
    case 0xE036:
        return .Function6
    case 0xE037:
        return .Function7
    case 0xE038:
        return .Function8
    case 0xE039:
        return .Function9
    case 0xE03A:
        return .Function10
    case 0xE03B:
        return .Function11
    case 0xE03C:
        return .Function12
    case 0xE03D:
        return .Meta
    case 0xE053:
        return .MetaRight
    default:
        return nil
    }
}

// https://w3c.github.io/webdriver/#dfn-dispatch-a-pointerdown-action
private func mouseButtonForW3CButton(_ button: UInt64) -> WebKit.MouseButton? {
    switch button {
    case 0:
        return .Left
    case 1:
        return .Middle
    case 2:
        return .Right
    // FIXME: Map the Back and Forward buttons on other ports. <https://webkit.org/b/329449>
    #if WTF_PLATFORM_MAC
    case 3:
        return .Back
    case 4:
        return .Forward
    #endif
    default:
        return nil
    }
}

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

private func flooredIntPoint(x: Double, y: Double) -> WebCore.IntPoint {
    WebCore.IntPoint(
        clampFloatToInt32(Float(x).rounded(.down)),
        clampFloatToInt32(Float(y).rounded(.down))
    )
}

private struct ProjectedSourceState {
    #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
    var pressedCharKeys: [Swift.String] = []
    #else
    var pressedCharKeys: [UInt32] = []
    #endif
    var pressedVirtualKeys: [(normalizedKey: WebKit.VirtualKey, rawKey: WebKit.VirtualKey)] = []
    var pressedMouseButton: WebKit.MouseButton?
    var mouseInteraction: WebKit.MouseInteraction?
    var origin: WebKit.MouseMoveOrigin?
    var nodeHandle: Swift.String?
    var location: WebCore.IntPoint?
    var scrollDelta: WebCore.IntSize?
    var durationSeconds: Double?

    init(_ state: WebKit.SwiftSimulatedInputSourceState) {
        for index in 0..<state.pressedCharKeys.size() {
            #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
            pressedCharKeys.append(state.pressedCharKeys[index].description)
            #else
            pressedCharKeys.append(state.pressedCharKeys[index].value)
            #endif
        }
        for index in 0..<state.pressedVirtualKeys.size() {
            let entry = state.pressedVirtualKeys[index]
            pressedVirtualKeys.append((normalizedKey: entry.normalizedKey, rawKey: entry.rawKey))
        }
        pressedMouseButton = Optional(fromCxx: state.pressedMouseButton)
        mouseInteraction = Optional(fromCxx: state.mouseInteraction)
        origin = Optional(fromCxx: state.origin)
        if let handle = Optional(fromCxx: state.nodeHandle) {
            nodeHandle = handle.description
        }
        location = Optional(fromCxx: state.location)
        scrollDelta = Optional(fromCxx: state.scrollDelta)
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
        for entry in pressedVirtualKeys {
            var cxxEntry = WebKit.SwiftSimulatedInputVirtualKeyEntry()
            cxxEntry.normalizedKey = entry.normalizedKey
            cxxEntry.rawKey = entry.rawKey
            result.pressedVirtualKeys.append(consuming: cxxEntry)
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
            result.location = .init(location)
        }
        if let scrollDelta {
            result.scrollDelta = .init(scrollDelta)
        }
        if let durationSeconds {
            result.duration = .init(WTF.Seconds(durationSeconds))
        }
        return result
    }
}

@available(*, unavailable)
extension ProjectedSourceState: Sendable {}

// https://w3c.github.io/webdriver/#dfn-dispatch-tick-actions
private func translateTicksToKeyFrames(
    state: BidiInputState,
    actionsByTick: [[BidiAction]],
    recordCancelEntries: Bool
) -> Result<(WebKit.BidiInputAgentSupport.SwiftKeyFrameVector, [BidiAction]), BidiInputError> {
    var projectedSourceStates: [Swift.String: ProjectedSourceState] = [:]
    var cancelEntries: [BidiAction] = []
    var keyFrames = WebKit.BidiInputAgentSupport.SwiftKeyFrameVector()

    for tick in actionsByTick {
        // https://w3c.github.io/webdriver/#dfn-computing-the-tick-duration
        var tickDuration: UInt64?
        for action in tick {
            if let duration = action.duration {
                tickDuration = max(tickDuration ?? 0, duration)
            }
        }

        var swiftKeyFrame = WebKit.BidiInputAgentSupport.SwiftKeyFrame()
        swiftKeyFrame.isResetKeyFrame = false

        for action in tick {
            // FIXME: Remove the platform-exclusive WEBDRIVER_*_INTERACTIONS guards and input source aliasing. <https://webkit.org/b/327296>
            #if !ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
            if action.sourceType == .wheel {
                return .failure("NotImplemented;Wheel input sources are not yet supported.")
            }
            #endif
            #if !ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS
            if action.sourceType == .key {
                return .failure("NotImplemented;Keyboard input sources are not yet supported.")
            }
            #endif

            let simulatedSourceRef = state.simulatedSource(for: action)
            var sourceState: ProjectedSourceState
            if let existing = projectedSourceStates[action.id] {
                sourceState = existing
            } else if let simulatedSource = simulatedSourceRef.get() {
                sourceState = ProjectedSourceState(WebKit.SimulatedInputDispatcher.readInputSourceState(simulatedSource))
            } else {
                sourceState = ProjectedSourceState(WebKit.SwiftSimulatedInputSourceState())
            }

            sourceState.durationSeconds = nil
            if action.sourceType == .pointer {
                if sourceState.mouseInteraction == .Up {
                    sourceState.pressedMouseButton = nil
                }
                sourceState.mouseInteraction = nil
                sourceState.origin = nil
                sourceState.nodeHandle = nil
                sourceState.location = nil
            }
            if action.sourceType == .wheel {
                sourceState.origin = nil
                sourceState.nodeHandle = nil
                sourceState.location = nil
                sourceState.scrollDelta = nil
            }

            switch action.type {
            case .pause:
                break

            case .keyDown:
                if let virtualKey = virtualKeyForKeyValue(action.value) {
                    let normalized = swiftNormalizedVirtualKey(virtualKey)
                    if !sourceState.pressedVirtualKeys.contains(where: { $0.normalizedKey == normalized }) {
                        sourceState.pressedVirtualKeys.append((normalizedKey: normalized, rawKey: virtualKey))
                    }
                } else {
                    #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
                    if !sourceState.pressedCharKeys.contains(action.value) {
                        sourceState.pressedCharKeys.append(action.value)
                    }
                    #else
                    guard let charKey = pressedCharKeyFromString(action.value) else {
                        return .failure("InvalidParameter;Invalid key value.")
                    }
                    if !sourceState.pressedCharKeys.contains(charKey) {
                        sourceState.pressedCharKeys.append(charKey)
                    }
                    #endif
                }
                if recordCancelEntries {
                    var keyUp = action
                    keyUp.type = .keyUp
                    cancelEntries.append(keyUp)
                }

            case .keyUp:
                if let virtualKey = virtualKeyForKeyValue(action.value) {
                    let normalized = swiftNormalizedVirtualKey(virtualKey)
                    sourceState.pressedVirtualKeys.removeAll { $0.normalizedKey == normalized }
                } else {
                    #if ENABLE_WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS
                    sourceState.pressedCharKeys.removeAll { $0 == action.value }
                    #else
                    guard let charKey = pressedCharKeyFromString(action.value) else {
                        return .failure("InvalidParameter;Invalid key value.")
                    }
                    sourceState.pressedCharKeys.removeAll { $0 == charKey }
                    #endif
                }

            case .pointerDown:
                // https://w3c.github.io/webdriver/#dfn-dispatch-a-pointerdown-action
                guard let button = mouseButtonForW3CButton(action.button) else {
                    return .failure("NotImplemented;This mouse button is not supported.")
                }
                if sourceState.pressedMouseButton == button {
                    break
                }
                if sourceState.pressedMouseButton != nil {
                    return .failure("NotImplemented;Pressing more than one mouse button at a time is not supported.")
                }
                sourceState.pressedMouseButton = button
                sourceState.mouseInteraction = .Down
                if recordCancelEntries {
                    var pointerUp = action
                    pointerUp.type = .pointerUp
                    pointerUp.duration = nil
                    cancelEntries.append(pointerUp)
                }

            case .pointerUp:
                // https://w3c.github.io/webdriver/#dfn-dispatch-a-pointerup-action
                guard let button = mouseButtonForW3CButton(action.button), sourceState.pressedMouseButton == button else {
                    break
                }
                sourceState.mouseInteraction = .Up

            case .pointerMove:
                // https://w3c.github.io/webdriver/#dfn-dispatch-a-pointermove-action
                sourceState.mouseInteraction = .Move
                switch action.origin {
                case .pointer:
                    sourceState.origin = .Pointer
                case .viewport:
                    sourceState.origin = .Viewport
                case .element:
                    sourceState.origin = .Element
                    sourceState.nodeHandle = action.originSharedID
                }
                sourceState.location = flooredIntPoint(x: action.x, y: action.y)

            case .scroll:
                switch action.origin {
                case .viewport:
                    sourceState.origin = .Viewport
                case .element:
                    sourceState.origin = .Element
                    sourceState.nodeHandle = action.originSharedID
                case .pointer:
                    assertionFailure("Invalid origin for a wheel source")
                    return .failure("InvalidParameter;Invalid origin for a wheel source.")
                }
                sourceState.location = flooredIntPoint(x: action.x, y: action.y)
                sourceState.scrollDelta = WebCore.IntSize(Int32(clamping: action.deltaX), Int32(clamping: action.deltaY))

            case .pointerCancel:
                return .failure("NotImplemented;This input source type is not supported yet.")
            }

            var duration = action.duration
            if duration == nil && (action.type == .pointerMove || action.type == .scroll) {
                duration = tickDuration
            }
            if let duration {
                sourceState.durationSeconds = Double(duration) / 1000.0
            }

            projectedSourceStates[action.id] = sourceState

            var entry = WebKit.BidiInputAgentSupport.SwiftKeyFrameEntry()
            entry.inputSource = simulatedSourceRef
            entry.state = sourceState.toCxx()
            swiftKeyFrame.entries.append(consuming: entry)
        }

        keyFrames.append(consuming: swiftKeyFrame)
    }

    return .success((keyFrames, cancelEntries))
}

private func buildSourceEntryVector(from state: BidiInputState) -> WebKit.BidiInputAgentSupport.SwiftSourceEntryVector {
    var sources = WebKit.BidiInputAgentSupport.SwiftSourceEntryVector()
    for (id, sourceRef) in state.simulatedSources {
        var entry = WebKit.BidiInputAgentSupport.SwiftSourceEntry()
        entry.id = WTF.String(fromUTF8: id)
        entry.inputSource = sourceRef
        sources.append(consuming: entry)
    }
    return sources
}

private func dispatchKeyFrames(
    session: WebKit.WebAutomationSession,
    state: BidiInputState,
    pageHandle: Swift.String,
    frameHandle: Swift.String,
    keyFramesResult: Result<WebKit.BidiInputAgentSupport.SwiftKeyFrameVector, BidiInputError>,
    beforeReply: (() -> Void)?,
    callbackID: UInt64,
    done: @escaping () -> Void
) {
    let keyFrames: WebKit.BidiInputAgentSupport.SwiftKeyFrameVector
    switch keyFramesResult {
    case .failure(let errorString):
        WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, WTF.String(fromUTF8: errorString.message))
        done()
        return
    case .success(let value):
        keyFrames = value
    }

    let pageHandleWTF = WTF.String(fromUTF8: pageHandle)
    let frameHandleWTF = WTF.String(fromUTF8: frameHandle)
    let sources = buildSourceEntryVector(from: state)

    // The keyframes reference SimulatedInputSources owned by the state.
    WebKit.BidiInputAgentSupport.runBidiInteractionSequence(
        session,
        pageHandleWTF,
        frameHandleWTF,
        keyFrames,
        sources,
        consuming: .init { cxxError in
            // Retain state across the async sequence.
            _ = state

            // https://w3c.github.io/webdriver-bidi/#get-a-navigable
            let errorProtocolString: WTF.String
            if !WebKit.BidiInputAgentSupport.isPageOpen(session, WTF.String(fromUTF8: pageHandle)) {
                errorProtocolString = WTF.String(fromUTF8: "FrameNotFound")
            } else if let error = Optional(fromCxx: cxxError) {
                let message = Optional(fromCxx: error.message)
                errorProtocolString = swiftAutomationCommandErrorToProtocolString(error.type, message != nil, message ?? WTF.String())
            } else {
                errorProtocolString = WTF.String()
            }

            beforeReply?()
            WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, errorProtocolString)
            done()
        }
    )
}

#endif // ENABLE_WEBDRIVER_*_INTERACTIONS

// MARK: - BidiInputAgentSwiftState

@_expose(Cxx)
final class BidiInputAgentSwiftState {
    // https://w3c.github.io/webdriver/#dfn-get-the-input-state — keyed by top-level context handle.
    private var inputStates: [Swift.String: BidiInputState] = [:]

    @used
    init() {}

    private func inputState(forTopLevelContext pageHandle: Swift.String) -> BidiInputState {
        if let existing = inputStates[pageHandle] {
            return existing
        }
        let created = BidiInputState()
        inputStates[pageHandle] = created
        return created
    }

    @used
    func willClosePage(_ session: WebKit.WebAutomationSession?, _ pageHandle: consuming WTF.String) {
        let key = pageHandle.description
        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
        if let session, let inputState = inputStates[key] {
            for sourceRef in inputState.simulatedSources.values {
                if let source = sourceRef.get(),
                    let button = Optional(fromCxx: WebKit.BidiInputAgentSupport.activePressedMouseButton(source))
                {
                    session.forgetPressedMouseButton(button)
                }
            }
        }
        #endif
        inputStates.removeValue(forKey: key)
    }

    @used
    func performActions(
        _ session: WebKit.WebAutomationSession,
        _ context: consuming WTF.String,
        _ actions: WTF.JSONImpl.Array,
        _ callbackID: UInt64
    ) {
        // "Let navigable be the result of trying to get a navigable with navigable id."
        var pageHandle = WTF.String()
        var frameHandle = WTF.String()
        var errorProtocolString = WTF.String()
        guard WebKit.BidiInputAgentSupport.extractBrowsingContextHandles(session, context, &pageHandle, &frameHandle, &errorProtocolString)
        else {
            WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, errorProtocolString)
            return
        }

        let pageHandleString = pageHandle.description
        let frameHandleString = frameHandle.description
        let inputState = inputState(forTopLevelContext: pageHandleString)

        let actionsByTick: [[BidiAction]]
        switch extractActionSequence(state: inputState, actions: actions) {
        case .failure(let errorDetails):
            WebKit.BidiInputAgentSupport.completeCallbackForSession(
                session,
                callbackID,
                WTF.String(fromUTF8: "InvalidParameter;\(errorDetails)")
            )
            return
        case .success(let ticks):
            actionsByTick = ticks
        }

        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
        let weakSession = WebKit.BidiInputAgentSupport.makeWeakSession(session)
        // https://w3c.github.io/webdriver/#dfn-actions-queue
        inputState.actionsQueue.enqueue { done in
            guard let liveSession = weakSession.get() else {
                done()
                return
            }

            // https://w3c.github.io/webdriver/#dfn-dispatch-actions
            let keyFramesResult: Result<WebKit.BidiInputAgentSupport.SwiftKeyFrameVector, BidiInputError>
            switch translateTicksToKeyFrames(state: inputState, actionsByTick: actionsByTick, recordCancelEntries: true) {
            case .failure(let errorString):
                keyFramesResult = .failure(errorString)
            case .success(let (keyFrames, newCancelEntries)):
                inputState.inputCancelList.append(contentsOf: newCancelEntries)
                keyFramesResult = .success(keyFrames)
            }

            dispatchKeyFrames(
                session: liveSession,
                state: inputState,
                pageHandle: pageHandleString,
                frameHandle: frameHandleString,
                keyFramesResult: keyFramesResult,
                beforeReply: nil,
                callbackID: callbackID,
                done: done
            )
        }
        #else
        WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, WTF.String(fromUTF8: "NotImplemented"))
        #endif
    }

    @used
    func releaseActions(
        _ session: WebKit.WebAutomationSession,
        _ context: consuming WTF.String,
        _ callbackID: UInt64
    ) {
        var pageHandle = WTF.String()
        var frameHandle = WTF.String()
        var errorProtocolString = WTF.String()
        guard WebKit.BidiInputAgentSupport.extractBrowsingContextHandles(session, context, &pageHandle, &frameHandle, &errorProtocolString)
        else {
            WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, errorProtocolString)
            return
        }

        let pageHandleString = pageHandle.description
        let frameHandleString = frameHandle.description
        let inputState = inputState(forTopLevelContext: pageHandleString)

        #if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS || ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS || ENABLE_WEBDRIVER_TOUCH_INTERACTIONS || ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
        let weakSession = WebKit.BidiInputAgentSupport.makeWeakSession(session)
        // https://w3c.github.io/webdriver/#dfn-actions-queue
        inputState.actionsQueue.enqueue { done in
            guard let liveSession = weakSession.get() else {
                done()
                return
            }

            // https://w3c.github.io/webdriver/#dfn-input-cancel-list
            var undoActions = inputState.inputCancelList
            inputState.inputCancelList = []
            undoActions.reverse()

            let ticks = undoActions.map { [$0] }
            let keyFramesResult = translateTicksToKeyFrames(
                state: inputState,
                actionsByTick: ticks,
                recordCancelEntries: false
            )
            .map { $0.0 }

            // https://w3c.github.io/webdriver/#dfn-reset-the-input-state
            dispatchKeyFrames(
                session: liveSession,
                state: inputState,
                pageHandle: pageHandleString,
                frameHandle: frameHandleString,
                keyFramesResult: keyFramesResult,
                beforeReply: { inputState.reset() },
                callbackID: callbackID,
                done: done
            )
        }
        #else
        inputState.reset()
        WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, WTF.String())
        #endif
    }

    @used
    func setFiles(
        _ session: WebKit.WebAutomationSession,
        _ context: consuming WTF.String,
        _ element: WTF.JSONImpl.Object,
        _ files: WTF.JSONImpl.Array,
        _ callbackID: UInt64
    ) {
        var pageHandle = WTF.String()
        var frameHandle = WTF.String()
        var errorProtocolString = WTF.String()
        guard WebKit.BidiInputAgentSupport.extractBrowsingContextHandles(session, context, &pageHandle, &frameHandle, &errorProtocolString)
        else {
            WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, errorProtocolString)
            return
        }

        var nodeHandle = WTF.String()
        guard WebKit.BidiInputAgentSupport.nodeHandleForSharedReference(session, element, &nodeHandle, &errorProtocolString) else {
            WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, errorProtocolString)
            return
        }

        let filesBase = jsonArrayBase(files)
        var paths = WebKit.BidiInputAgentSupport.StringVector()
        for index in 0..<filesBase.length() {
            let value = filesBase.get(index).ptr()
            guard value.type() == .String else {
                WebKit.BidiInputAgentSupport.completeCallbackForSession(
                    session,
                    callbackID,
                    WTF.String(fromUTF8: "InvalidParameter;'files' must be an array of strings")
                )
                return
            }
            var path = WTF.String()
            _ = value.asString(&path)
            paths.append(consuming: path)
        }

        WebKit.BidiInputAgentSupport.setFilesForBidi(
            session,
            pageHandle,
            frameHandle,
            nodeHandle,
            paths,
            consuming: .init { cxxError in
                let protocolError: WTF.String
                if let error = Optional(fromCxx: cxxError) {
                    let message = Optional(fromCxx: error.message)
                    protocolError = swiftAutomationCommandErrorToProtocolString(error.type, message != nil, message ?? WTF.String())
                } else {
                    protocolError = WTF.String()
                }
                WebKit.BidiInputAgentSupport.completeCallbackForSession(session, callbackID, protocolError)
            }
        )
    }
}

#endif
