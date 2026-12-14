// Copyright (C) 2017 Igalia S.L.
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

internal import WebKit_Internal
internal import wtf

// Standard X11/GDK mouse button numbers.
private let gdkButtonPrimary: UInt32 = 1
private let gdkButtonMiddle: UInt32 = 2
private let gdkButtonSecondary: UInt32 = 3

// Standard X11/GDK keysym values from <gdk/gdkkeysyms.h>.
private let gdkKeySpace: UInt32 = 0x0020
private let gdkKeySemicolon: UInt32 = 0x003B
private let gdkKeyEqual: UInt32 = 0x003D
private let gdkKeyBackSpace: UInt32 = 0xFF08
private let gdkKeyTab: UInt32 = 0xFF09
private let gdkKeyClear: UInt32 = 0xFF0B
private let gdkKeyReturn: UInt32 = 0xFF0D
private let gdkKeyPause: UInt32 = 0xFF13
private let gdkKeyEscape: UInt32 = 0xFF1B
private let gdkKeyHome: UInt32 = 0xFF50
private let gdkKeyLeft: UInt32 = 0xFF51
private let gdkKeyUp: UInt32 = 0xFF52
private let gdkKeyRight: UInt32 = 0xFF53
private let gdkKeyDown: UInt32 = 0xFF54
private let gdkKeyPageUp: UInt32 = 0xFF55
private let gdkKeyPageDown: UInt32 = 0xFF56
private let gdkKeyEnd: UInt32 = 0xFF57
private let gdkKeyExecute: UInt32 = 0xFF62
private let gdkKeyInsert: UInt32 = 0xFF63
private let gdkKeyCancel: UInt32 = 0xFF69
private let gdkKeyHelp: UInt32 = 0xFF6A
private let gdkKeyKPHome: UInt32 = 0xFF95
private let gdkKeyKPLeft: UInt32 = 0xFF96
private let gdkKeyKPUp: UInt32 = 0xFF97
private let gdkKeyKPRight: UInt32 = 0xFF98
private let gdkKeyKPDown: UInt32 = 0xFF99
private let gdkKeyKPPageUp: UInt32 = 0xFF9A
private let gdkKeyKPPageDown: UInt32 = 0xFF9B
private let gdkKeyKPEnd: UInt32 = 0xFF9C
private let gdkKeyKPInsert: UInt32 = 0xFF9E
private let gdkKeyKPDelete: UInt32 = 0xFF9F
private let gdkKeyKPMultiply: UInt32 = 0xFFAA
private let gdkKeyKPAdd: UInt32 = 0xFFAB
private let gdkKeyKPSeparator: UInt32 = 0xFFAC
private let gdkKeyKPSubtract: UInt32 = 0xFFAD
private let gdkKeyKPDecimal: UInt32 = 0xFFAE
private let gdkKeyKPDivide: UInt32 = 0xFFAF
private let gdkKeyKP0: UInt32 = 0xFFB0
private let gdkKeyKP1: UInt32 = 0xFFB1
private let gdkKeyKP2: UInt32 = 0xFFB2
private let gdkKeyKP3: UInt32 = 0xFFB3
private let gdkKeyKP4: UInt32 = 0xFFB4
private let gdkKeyKP5: UInt32 = 0xFFB5
private let gdkKeyKP6: UInt32 = 0xFFB6
private let gdkKeyKP7: UInt32 = 0xFFB7
private let gdkKeyKP8: UInt32 = 0xFFB8
private let gdkKeyKP9: UInt32 = 0xFFB9
private let gdkKeyF1: UInt32 = 0xFFBE
private let gdkKeyF2: UInt32 = 0xFFBF
private let gdkKeyF3: UInt32 = 0xFFC0
private let gdkKeyF4: UInt32 = 0xFFC1
private let gdkKeyF5: UInt32 = 0xFFC2
private let gdkKeyF6: UInt32 = 0xFFC3
private let gdkKeyF7: UInt32 = 0xFFC4
private let gdkKeyF8: UInt32 = 0xFFC5
private let gdkKeyF9: UInt32 = 0xFFC6
private let gdkKeyF10: UInt32 = 0xFFC7
private let gdkKeyF11: UInt32 = 0xFFC8
private let gdkKeyF12: UInt32 = 0xFFC9
private let gdkKeyShiftL: UInt32 = 0xFFE1
private let gdkKeyShiftR: UInt32 = 0xFFE2
private let gdkKeyControlL: UInt32 = 0xFFE3
private let gdkKeyControlR: UInt32 = 0xFFE4
private let gdkKeyMetaL: UInt32 = 0xFFE7
private let gdkKeyMetaR: UInt32 = 0xFFE8
private let gdkKeyAltL: UInt32 = 0xFFE9
private let gdkKeyAltR: UInt32 = 0xFFEA
private let gdkKeyDelete: UInt32 = 0xFFFF

// Matching WebKit::MouseEventType raw values from WebKitWebViewBaseInternal.h.
private let mouseEventTypePress: UInt8 = 0
private let mouseEventTypeRelease: UInt8 = 1
private let mouseEventTypeMotion: UInt8 = 2

// Matching WebKit::KeyEventType raw values from WebKitWebViewBaseInternal.h.
private let keyEventTypePress: UInt8 = 0
private let keyEventTypeRelease: UInt8 = 1
private let keyEventTypeInsert: UInt8 = 2

private let base64Alphabet: [UInt8] = [
    0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F, 0x50,
    0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66,
    0x67, 0x68, 0x69, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76,
    0x77, 0x78, 0x79, 0x7A, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x2B, 0x2F,
]

#if ENABLE_WEBDRIVER_MOUSE_INTERACTIONS
private struct SynthesizedMouseEvent {
    let type: UInt8
    let button: UInt32
    let buttons: UInt32
    let clickCount: Int32
}

@_expose(Cxx)
final class GtkMouseInteractionPlan {
    private let updatedCurrentModifiers: UInt32
    private let events: [SynthesizedMouseEvent]

    fileprivate init(updatedCurrentModifiers: UInt32, events: [SynthesizedMouseEvent]) {
        self.updatedCurrentModifiers = updatedCurrentModifiers
        self.events = events
    }

    @used
    func updatedModifiers() -> UInt32 {
        updatedCurrentModifiers
    }

    @used
    func eventCount() -> UInt32 {
        UInt32(events.count)
    }

    @used
    func eventType(_ index: UInt32) -> UInt8 {
        events[Int(index)].type
    }

    @used
    func eventButton(_ index: UInt32) -> UInt32 {
        events[Int(index)].button
    }

    @used
    func eventButtons(_ index: UInt32) -> UInt32 {
        events[Int(index)].buttons
    }

    @used
    func eventClickCount(_ index: UInt32) -> Int32 {
        events[Int(index)].clickCount
    }
}

@_expose(Cxx)
@used
func gtkModifiersToEventState(
    _ webModifiersRaw: UInt8,
    _ controlMask: UInt32,
    _ shiftMask: UInt32,
    _ metaMask: UInt32,
    _ lockMask: UInt32
) -> UInt32 {
    var state: UInt32 = 0
    if (webModifiersRaw & WebKit.WebEventModifier.ControlKey.rawValue) != 0 {
        state |= controlMask
    }
    if (webModifiersRaw & WebKit.WebEventModifier.ShiftKey.rawValue) != 0 {
        state |= shiftMask
    }
    if (webModifiersRaw & WebKit.WebEventModifier.AltKey.rawValue) != 0 {
        state |= metaMask
    }
    if (webModifiersRaw & WebKit.WebEventModifier.CapsLockKey.rawValue) != 0 {
        state |= lockMask
    }
    return state
}

@_expose(Cxx)
@used
func gtkMouseButtonForAutomationButton(_ button: consuming WebKit.MouseButton) -> UInt32 {
    // FIXME: Add support for the forward and backward mouse buttons.
    switch button {
    case .None, .Left:
        return gdkButtonPrimary
    case .Right:
        return gdkButtonSecondary
    default:
        return gdkButtonMiddle
    }
}

@_expose(Cxx)
@used
func gtkPlanMouseInteraction(
    _ interaction: consuming WebKit.MouseInteraction,
    _ gdkButton: UInt32,
    _ buttonModifier: UInt32,
    _ currentModifiers: UInt32,
    _ clickCount: UInt32
) -> GtkMouseInteractionPlan {
    switch interaction {
    case .Move:
        return GtkMouseInteractionPlan(
            updatedCurrentModifiers: currentModifiers,
            events: [
                SynthesizedMouseEvent(
                    type: mouseEventTypeMotion,
                    button: 0,
                    buttons: currentModifiers,
                    clickCount: 0
                )
            ]
        )
    case .Down:
        let updated = currentModifiers | buttonModifier
        return GtkMouseInteractionPlan(
            updatedCurrentModifiers: updated,
            events: [
                SynthesizedMouseEvent(
                    type: mouseEventTypePress,
                    button: gdkButton,
                    buttons: updated,
                    clickCount: Int32(bitPattern: clickCount)
                )
            ]
        )
    case .Up:
        let updated = currentModifiers & ~buttonModifier
        return GtkMouseInteractionPlan(
            updatedCurrentModifiers: updated,
            events: [
                SynthesizedMouseEvent(
                    type: mouseEventTypeRelease,
                    button: gdkButton,
                    buttons: updated,
                    clickCount: 0
                )
            ]
        )
    case .SingleClick:
        return GtkMouseInteractionPlan(
            updatedCurrentModifiers: currentModifiers,
            events: [
                SynthesizedMouseEvent(
                    type: mouseEventTypePress,
                    button: gdkButton,
                    buttons: currentModifiers | buttonModifier,
                    clickCount: 1
                ),
                SynthesizedMouseEvent(
                    type: mouseEventTypeRelease,
                    button: gdkButton,
                    buttons: currentModifiers,
                    clickCount: 0
                ),
            ]
        )
    case .DoubleClick:
        return GtkMouseInteractionPlan(
            updatedCurrentModifiers: currentModifiers,
            events: [
                SynthesizedMouseEvent(
                    type: mouseEventTypePress,
                    button: gdkButton,
                    buttons: currentModifiers | buttonModifier,
                    clickCount: 1
                ),
                SynthesizedMouseEvent(
                    type: mouseEventTypeRelease,
                    button: gdkButton,
                    buttons: currentModifiers,
                    clickCount: 0
                ),
                SynthesizedMouseEvent(
                    type: mouseEventTypePress,
                    button: gdkButton,
                    buttons: currentModifiers | buttonModifier,
                    clickCount: 2
                ),
                SynthesizedMouseEvent(
                    type: mouseEventTypeRelease,
                    button: gdkButton,
                    buttons: currentModifiers,
                    clickCount: 0
                ),
            ]
        )
    @unknown default:
        return GtkMouseInteractionPlan(updatedCurrentModifiers: currentModifiers, events: [])
    }
}

@_expose(Cxx)
@used
func gtkWebModifiersFromRaw(
    _ rawModifiers: UInt32,
    _ controlMask: UInt32,
    _ shiftMask: UInt32,
    _ metaMask: UInt32,
    _ lockMask: UInt32
) -> UInt8 {
    var webModifiers: UInt8 = 0
    if (rawModifiers & metaMask) != 0 {
        webModifiers |= WebKit.WebEventModifier.AltKey.rawValue
    }
    if (rawModifiers & controlMask) != 0 {
        webModifiers |= WebKit.WebEventModifier.ControlKey.rawValue
    }
    if (rawModifiers & shiftMask) != 0 {
        webModifiers |= WebKit.WebEventModifier.ShiftKey.rawValue
    }
    if (rawModifiers & lockMask) != 0 {
        webModifiers |= WebKit.WebEventModifier.CapsLockKey.rawValue
    }
    return webModifiers
}
#endif

#if ENABLE_WEBDRIVER_KEYBOARD_INTERACTIONS
@_expose(Cxx)
@used
func gtkKeyCodeForVirtualKey(_ key: consuming WebKit.VirtualKey) -> UInt32 {
    switch key {
    case .Shift:
        return gdkKeyShiftL
    case .ShiftRight:
        return gdkKeyShiftR
    case .Control:
        return gdkKeyControlL
    case .ControlRight:
        return gdkKeyControlR
    case .Alternate:
        return gdkKeyAltL
    case .AlternateRight:
        return gdkKeyAltR
    case .Meta:
        return gdkKeyMetaL
    case .MetaRight:
        return gdkKeyMetaR
    case .Command, .CommandRight:
        return gdkKeyExecute
    case .Help:
        return gdkKeyHelp
    case .Backspace:
        return gdkKeyBackSpace
    case .Tab:
        return gdkKeyTab
    case .Clear:
        return gdkKeyClear
    case .Enter:
        return gdkKeyReturn
    case .Pause:
        return gdkKeyPause
    case .Cancel:
        return gdkKeyCancel
    case .Escape:
        return gdkKeyEscape
    case .PageUp:
        return gdkKeyPageUp
    case .PageUpRight:
        return gdkKeyKPPageUp
    case .PageDown:
        return gdkKeyPageDown
    case .PageDownRight:
        return gdkKeyKPPageDown
    case .End:
        return gdkKeyEnd
    case .EndRight:
        return gdkKeyKPEnd
    case .Home:
        return gdkKeyHome
    case .HomeRight:
        return gdkKeyKPHome
    case .LeftArrow:
        return gdkKeyLeft
    case .LeftArrowRight:
        return gdkKeyKPLeft
    case .UpArrow:
        return gdkKeyUp
    case .UpArrowRight:
        return gdkKeyKPUp
    case .RightArrow:
        return gdkKeyRight
    case .RightArrowRight:
        return gdkKeyKPRight
    case .DownArrow:
        return gdkKeyDown
    case .DownArrowRight:
        return gdkKeyKPDown
    case .Insert:
        return gdkKeyInsert
    case .InsertRight:
        return gdkKeyKPInsert
    case .Delete:
        return gdkKeyDelete
    case .DeleteRight:
        return gdkKeyKPDelete
    case .Space:
        return gdkKeySpace
    case .Semicolon:
        return gdkKeySemicolon
    case .Equals:
        return gdkKeyEqual
    case .Return:
        return gdkKeyReturn
    case .NumberPad0:
        return gdkKeyKP0
    case .NumberPad1:
        return gdkKeyKP1
    case .NumberPad2:
        return gdkKeyKP2
    case .NumberPad3:
        return gdkKeyKP3
    case .NumberPad4:
        return gdkKeyKP4
    case .NumberPad5:
        return gdkKeyKP5
    case .NumberPad6:
        return gdkKeyKP6
    case .NumberPad7:
        return gdkKeyKP7
    case .NumberPad8:
        return gdkKeyKP8
    case .NumberPad9:
        return gdkKeyKP9
    case .NumberPadMultiply:
        return gdkKeyKPMultiply
    case .NumberPadAdd:
        return gdkKeyKPAdd
    case .NumberPadSubtract:
        return gdkKeyKPSubtract
    case .NumberPadSeparator:
        return gdkKeyKPSeparator
    case .NumberPadDecimal:
        return gdkKeyKPDecimal
    case .NumberPadDivide:
        return gdkKeyKPDivide
    case .Function1:
        return gdkKeyF1
    case .Function2:
        return gdkKeyF2
    case .Function3:
        return gdkKeyF3
    case .Function4:
        return gdkKeyF4
    case .Function5:
        return gdkKeyF5
    case .Function6:
        return gdkKeyF6
    case .Function7:
        return gdkKeyF7
    case .Function8:
        return gdkKeyF8
    case .Function9:
        return gdkKeyF9
    case .Function10:
        return gdkKeyF10
    case .Function11:
        return gdkKeyF11
    case .Function12:
        return gdkKeyF12
    @unknown default:
        assertionFailure("Unknown virtual key")
        return 0
    }
}

private func gtkModifierMaskForKeyCode(
    _ keyCode: UInt32,
    shiftMask: UInt32,
    controlMask: UInt32,
    mod1Mask: UInt32,
    metaMask: UInt32
) -> UInt32 {
    switch keyCode {
    case gdkKeyShiftL, gdkKeyShiftR:
        return shiftMask
    case gdkKeyControlL, gdkKeyControlR:
        return controlMask
    case gdkKeyAltL, gdkKeyAltR:
        return mod1Mask
    case gdkKeyMetaL, gdkKeyMetaR:
        return metaMask
    default:
        return 0
    }
}

@_expose(Cxx)
@used
func gtkPlanKeyboardInteraction(
    _ interaction: consuming WebKit.KeyboardInteraction,
    _ keyCode: UInt32,
    _ currentModifiers: inout UInt32,
    _ shiftMask: UInt32,
    _ controlMask: UInt32,
    _ mod1Mask: UInt32,
    _ metaMask: UInt32
) -> UInt8 {
    let modifiers = gtkModifierMaskForKeyCode(
        keyCode,
        shiftMask: shiftMask,
        controlMask: controlMask,
        mod1Mask: mod1Mask,
        metaMask: metaMask
    )

    switch interaction {
    case .KeyPress:
        currentModifiers |= modifiers
        return keyEventTypePress
    case .KeyRelease:
        currentModifiers &= ~modifiers
        return keyEventTypeRelease
    case .InsertByKey:
        return keyEventTypeInsert
    @unknown default:
        return keyEventTypeInsert
    }
}
#endif

#if ENABLE_WEBDRIVER_WHEEL_INTERACTIONS
@_expose(Cxx)
@used
func gtkWheelScrollDelta(
    _ deltaWidth: Int32,
    _ deltaHeight: Int32,
    _ pixelsPerLineStep: Float,
    _ outDeltaX: inout Float,
    _ outDeltaY: inout Float
) {
    let scale: Float = 1.0 / pixelsPerLineStep
    outDeltaX = -(Float(deltaWidth) * scale)
    outDeltaY = -(Float(deltaHeight) * scale)
}
#endif

@_expose(Cxx)
@used
func gtkEncodePNGBytesToBase64(_ pngBytes: consuming WTF.String) -> WTF.String {
    if pngBytes.isEmpty() {
        return WTF.String(utf16Units: [])
    }
    guard pngBytes.is8Bit() else {
        return WTF.String()
    }

    let input: Span<WTF.Latin1Character> = pngBytes.span8()
    let inputCount = input.count
    let encodedCount = ((inputCount + 2) / 3) * 4

    var output: [UInt8] = []
    output.reserveCapacity(encodedCount)

    var index = 0
    while index + 3 <= inputCount {
        let b0 = input[index].value
        let b1 = input[index + 1].value
        let b2 = input[index + 2].value
        output.append(base64Alphabet[Int(b0 >> 2)])
        output.append(base64Alphabet[Int(((b0 & 0x03) << 4) | (b1 >> 4))])
        output.append(base64Alphabet[Int(((b1 & 0x0F) << 2) | (b2 >> 6))])
        output.append(base64Alphabet[Int(b2 & 0x3F)])
        index += 3
    }

    let remaining = inputCount - index
    if remaining == 1 {
        let b0 = input[index].value
        output.append(base64Alphabet[Int(b0 >> 2)])
        output.append(base64Alphabet[Int((b0 & 0x03) << 4)])
        output.append(0x3D)
        output.append(0x3D)
    } else if remaining == 2 {
        let b0 = input[index].value
        let b1 = input[index + 1].value
        output.append(base64Alphabet[Int(b0 >> 2)])
        output.append(base64Alphabet[Int(((b0 & 0x03) << 4) | (b1 >> 4))])
        output.append(base64Alphabet[Int((b1 & 0x0F) << 2)])
        output.append(0x3D)
    }

    return WTF.String(WTF.latin1CharactersOfBytes(output.span))
}
