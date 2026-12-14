// Copyright (C) 2021-2026 Apple Inc. All rights reserved.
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
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY,
// OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSMathValue
internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSStyleValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import wtf

// Swift operators import every visible C++ operator of the same name; these modules define reference types that some of
// them name.
#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - Math Serialization (`calc()`, `min()`, `max()`, `clamp()`)

func serializeNumericValue(
    _ numeric: WebCore.CSSNumericValue,
    nested: Bool,
    withoutParens: Bool,
    into buffer: inout CodeUnitBuffer
) {
    // https://drafts.css-houdini.org/css-typed-om/#calc-serialization
    let type = numeric.styleValueType()
    switch type {
    case .CSSUnitValue:
        buffer.appendFormattedNumber(numeric.unitValue())
        buffer.appendUnitName(numeric.unitType())

    case .CSSMathSum, .CSSMathProduct:
        let isSum = type == .CSSMathSum
        if !withoutParens {
            if nested {
                buffer.appendASCII(0x28)
            } else {
                buffer.appendASCII(0x63, 0x61, 0x6C, 0x63, 0x28)
            }
        }
        var index = 0
        while let operand = numeric.mathOperand(index) {
            if index > 0 {
                if isSum && operand.styleValueType() == .CSSMathNegate, let inner = operand.mathOperand(0) {
                    buffer.appendASCII(0x20, 0x2D, 0x20)
                    serializeNumericValue(inner, nested: true, withoutParens: withoutParens, into: &buffer)
                    index += 1
                    continue
                }
                if !isSum && operand.styleValueType() == .CSSMathInvert, let inner = operand.mathOperand(0) {
                    buffer.appendASCII(0x20, 0x2F, 0x20)
                    serializeNumericValue(inner, nested: true, withoutParens: withoutParens, into: &buffer)
                    index += 1
                    continue
                }
                buffer.appendASCII(0x20, isSum ? 0x2B : 0x2A, 0x20)
            }
            serializeNumericValue(operand, nested: true, withoutParens: withoutParens, into: &buffer)
            index += 1
        }
        if !withoutParens { buffer.appendASCII(0x29) }

    case .CSSMathNegate, .CSSMathInvert:
        let isNegate = type == .CSSMathNegate
        if !withoutParens {
            if nested {
                buffer.appendASCII(0x28)
            } else {
                buffer.appendASCII(0x63, 0x61, 0x6C, 0x63, 0x28)
            }
        }
        if isNegate {
            buffer.appendASCII(0x2D)
        } else {
            buffer.appendASCII(0x31, 0x20, 0x2F, 0x20)
        }
        if let operand = numeric.mathOperand(0) {
            serializeNumericValue(operand, nested: nested, withoutParens: withoutParens, into: &buffer)
        }
        if !withoutParens { buffer.appendASCII(0x29) }

    case .CSSMathMin, .CSSMathMax:
        let isMin = type == .CSSMathMin
        if !withoutParens {
            if isMin {
                buffer.appendASCII(0x6D, 0x69, 0x6E, 0x28)
            } else {
                buffer.appendASCII(0x6D, 0x61, 0x78, 0x28)
            }
        }
        var index = 0
        while let operand = numeric.mathOperand(index) {
            if index > 0 { buffer.appendASCII(0x2C, 0x20) }
            serializeNumericValue(operand, nested: true, withoutParens: true, into: &buffer)
            index += 1
        }
        if !withoutParens { buffer.appendASCII(0x29) }

    case .CSSMathClamp:
        buffer.appendASCII(0x63, 0x6C, 0x61)
        buffer.appendASCII(0x6D, 0x70, 0x28)
        if let lower = numeric.mathOperand(0) {
            serializeNumericValue(lower, nested: true, withoutParens: true, into: &buffer)
        }
        buffer.appendASCII(0x2C, 0x20)
        if let value = numeric.mathOperand(1) {
            serializeNumericValue(value, nested: true, withoutParens: true, into: &buffer)
        }
        buffer.appendASCII(0x2C, 0x20)
        if let upper = numeric.mathOperand(2) {
            serializeNumericValue(upper, nested: true, withoutParens: true, into: &buffer)
        }
        buffer.appendASCII(0x29)

    default:
        break
    }
}

func cssTypedOMMathSerialize(_ numeric: WebCore.CSSNumericValue, _ nested: Bool, _ withoutParens: Bool) -> WTF.String {
    var buffer = CodeUnitBuffer()
    serializeNumericValue(numeric, nested: nested, withoutParens: withoutParens, into: &buffer)
    return buffer.makeWTFString()
}

extension WebCore.CSSMathValue {
    @cxx
    @implementation
    func serializeMath(_ nested: Bool, _ withoutParens: Bool) -> WTF.String {
        cssTypedOMMathSerialize(self, nested, withoutParens)
    }
}
