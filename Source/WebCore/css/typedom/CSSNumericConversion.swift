// Copyright (C) 2019-2026 Apple Inc. All rights reserved.
// Copyright (C) 2025-2026 Samuel Weinig <sam@webkit.org>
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

internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSUnitValue
internal import WebCore_Private.Core.ExceptionCode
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

// MARK: - Unit Serialization Ordering

func unitSerializationName(_ unit: WebCore.CSSUnitType) -> Swift.String {
    switch unit {
    case .Cap: return "cap"
    case .Ch: return "ch"
    case .Cm: return "cm"
    case .Cqb: return "cqb"
    case .Cqh: return "cqh"
    case .Cqi: return "cqi"
    case .Cqmax: return "cqmax"
    case .Cqmin: return "cqmin"
    case .Cqw: return "cqw"
    case .Deg: return "deg"
    case .Dpcm: return "dpcm"
    case .Dpi: return "dpi"
    case .Dppx: return "dppx"
    case .Dvb: return "dvb"
    case .Dvh: return "dvh"
    case .Dvi: return "dvi"
    case .Dvmax: return "dvmax"
    case .Dvmin: return "dvmin"
    case .Dvw: return "dvw"
    case .Em: return "em"
    case .Ex: return "ex"
    case .Fr: return "fr"
    case .Grad: return "grad"
    case .Hz: return "hz"
    case .Ic: return "ic"
    case .In: return "in"
    case .Khz: return "khz"
    case .Lh: return "lh"
    case .Lvb: return "lvb"
    case .Lvh: return "lvh"
    case .Lvi: return "lvi"
    case .Lvmax: return "lvmax"
    case .Lvmin: return "lvmin"
    case .Lvw: return "lvw"
    case .Mm: return "mm"
    case .Ms: return "ms"
    case .Pc: return "pc"
    case .Percentage: return "%"
    case .Pt: return "pt"
    case .Px: return "px"
    case .Q: return "q"
    case .Rad: return "rad"
    case .Rcap: return "rcap"
    case .Rch: return "rch"
    case .Rem: return "rem"
    case .Rex: return "rex"
    case .Ric: return "ric"
    case .Rlh: return "rlh"
    case .S: return "s"
    case .Svb: return "svb"
    case .Svh: return "svh"
    case .Svi: return "svi"
    case .Svmax: return "svmax"
    case .Svmin: return "svmin"
    case .Svw: return "svw"
    case .Turn: return "turn"
    case .Vb: return "vb"
    case .Vh: return "vh"
    case .Vi: return "vi"
    case .Vmax: return "vmax"
    case .Vmin: return "vmin"
    case .Vw: return "vw"
    case .X: return "x"
    default: return ""
    }
}

@inline(always)
private func packASCII(_ b0: UInt8) -> UInt64 {
    1 | (UInt64(b0) << 8)
}

@inline(always)
private func packASCII(_ b0: UInt8, _ b1: UInt8) -> UInt64 {
    2 | (UInt64(b0) << 8) | (UInt64(b1) << 16)
}

@inline(always)
private func packASCII(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8) -> UInt64 {
    3 | (UInt64(b0) << 8) | (UInt64(b1) << 16) | (UInt64(b2) << 24)
}

@inline(always)
private func packASCII(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8, _ b3: UInt8) -> UInt64 {
    4 | (UInt64(b0) << 8) | (UInt64(b1) << 16) | (UInt64(b2) << 24) | (UInt64(b3) << 32)
}

@inline(always)
private func packASCII(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8, _ b3: UInt8, _ b4: UInt8) -> UInt64 {
    5 | (UInt64(b0) << 8) | (UInt64(b1) << 16) | (UInt64(b2) << 24) | (UInt64(b3) << 32) | (UInt64(b4) << 40)
}

extension CodeUnitBuffer {
    @inline(never)
    mutating func appendUnitName(_ unit: WebCore.CSSUnitType) {
        let packed: UInt64
        switch unit {
        case .Cap: packed = packASCII(0x63, 0x61, 0x70)
        case .Ch: packed = packASCII(0x63, 0x68)
        case .Cm: packed = packASCII(0x63, 0x6D)
        case .Cqb: packed = packASCII(0x63, 0x71, 0x62)
        case .Cqh: packed = packASCII(0x63, 0x71, 0x68)
        case .Cqi: packed = packASCII(0x63, 0x71, 0x69)
        case .Cqmax: packed = packASCII(0x63, 0x71, 0x6D, 0x61, 0x78)
        case .Cqmin: packed = packASCII(0x63, 0x71, 0x6D, 0x69, 0x6E)
        case .Cqw: packed = packASCII(0x63, 0x71, 0x77)
        case .Deg: packed = packASCII(0x64, 0x65, 0x67)
        case .Dpcm: packed = packASCII(0x64, 0x70, 0x63, 0x6D)
        case .Dpi: packed = packASCII(0x64, 0x70, 0x69)
        case .Dppx: packed = packASCII(0x64, 0x70, 0x70, 0x78)
        case .Dvb: packed = packASCII(0x64, 0x76, 0x62)
        case .Dvh: packed = packASCII(0x64, 0x76, 0x68)
        case .Dvi: packed = packASCII(0x64, 0x76, 0x69)
        case .Dvmax: packed = packASCII(0x64, 0x76, 0x6D, 0x61, 0x78)
        case .Dvmin: packed = packASCII(0x64, 0x76, 0x6D, 0x69, 0x6E)
        case .Dvw: packed = packASCII(0x64, 0x76, 0x77)
        case .Em: packed = packASCII(0x65, 0x6D)
        case .Ex: packed = packASCII(0x65, 0x78)
        case .Fr: packed = packASCII(0x66, 0x72)
        case .Grad: packed = packASCII(0x67, 0x72, 0x61, 0x64)
        case .Hz: packed = packASCII(0x68, 0x7A)
        case .Ic: packed = packASCII(0x69, 0x63)
        case .In: packed = packASCII(0x69, 0x6E)
        case .Khz: packed = packASCII(0x6B, 0x68, 0x7A)
        case .Lh: packed = packASCII(0x6C, 0x68)
        case .Lvb: packed = packASCII(0x6C, 0x76, 0x62)
        case .Lvh: packed = packASCII(0x6C, 0x76, 0x68)
        case .Lvi: packed = packASCII(0x6C, 0x76, 0x69)
        case .Lvmax: packed = packASCII(0x6C, 0x76, 0x6D, 0x61, 0x78)
        case .Lvmin: packed = packASCII(0x6C, 0x76, 0x6D, 0x69, 0x6E)
        case .Lvw: packed = packASCII(0x6C, 0x76, 0x77)
        case .Mm: packed = packASCII(0x6D, 0x6D)
        case .Ms: packed = packASCII(0x6D, 0x73)
        case .Pc: packed = packASCII(0x70, 0x63)
        case .Percentage: packed = packASCII(0x25)
        case .Pt: packed = packASCII(0x70, 0x74)
        case .Px: packed = packASCII(0x70, 0x78)
        case .Q: packed = packASCII(0x71)
        case .Rad: packed = packASCII(0x72, 0x61, 0x64)
        case .Rcap: packed = packASCII(0x72, 0x63, 0x61, 0x70)
        case .Rch: packed = packASCII(0x72, 0x63, 0x68)
        case .Rem: packed = packASCII(0x72, 0x65, 0x6D)
        case .Rex: packed = packASCII(0x72, 0x65, 0x78)
        case .Ric: packed = packASCII(0x72, 0x69, 0x63)
        case .Rlh: packed = packASCII(0x72, 0x6C, 0x68)
        case .S: packed = packASCII(0x73)
        case .Svb: packed = packASCII(0x73, 0x76, 0x62)
        case .Svh: packed = packASCII(0x73, 0x76, 0x68)
        case .Svi: packed = packASCII(0x73, 0x76, 0x69)
        case .Svmax: packed = packASCII(0x73, 0x76, 0x6D, 0x61, 0x78)
        case .Svmin: packed = packASCII(0x73, 0x76, 0x6D, 0x69, 0x6E)
        case .Svw: packed = packASCII(0x73, 0x76, 0x77)
        case .Turn: packed = packASCII(0x74, 0x75, 0x72, 0x6E)
        case .Vb: packed = packASCII(0x76, 0x62)
        case .Vh: packed = packASCII(0x76, 0x68)
        case .Vi: packed = packASCII(0x76, 0x69)
        case .Vmax: packed = packASCII(0x76, 0x6D, 0x61, 0x78)
        case .Vmin: packed = packASCII(0x76, 0x6D, 0x69, 0x6E)
        case .Vw: packed = packASCII(0x76, 0x77)
        case .X: packed = packASCII(0x78)
        default: return
        }
        appendPackedASCII(packed)
    }
}

// MARK: - Conversion (`to` & `toSum`)

@_expose(Cxx)
func cssTypedOMNumericToUnit(
    _ base: WebCore.CSSNumericValue,
    _ unit: WebCore.CSSUnitType
)
    -> WebCore.CSSTypedOMResult
{
    guard isValidCSSNumericUnit(unit) else {
        return failTypedOMResult(.SyntaxError)
    }
    if base.styleValueType() == .CSSUnitValue {
        guard let converted = convertUnitValue(base.unitValue(), from: base.unitType(), to: unit) else {
            return failTypedOMResult(.TypeError)
        }
        return okTypedOMResult(WebCore.CSSUnitValue.create(converted, unit).get())
    }
    guard case .ok(let addends) = extractSumUnitAddends(base), addends.count == 1 else {
        return failTypedOMResult(.TypeError)
    }
    let addend = addends[0]
    guard let converted = convertUnitValue(addend.value, from: addend.unit, to: unit) else {
        return failTypedOMResult(.TypeError)
    }
    let created = WebCore.CSSUnitValue.create(converted, unit)
    return okTypedOMResult(created.get())
}

@_expose(Cxx)
func cssTypedOMNumericToSum(
    _ base: WebCore.CSSNumericValue,
    _ units: consuming WebCore.CSSTypedOMStringList
) -> WebCore.CSSTypedOMResult {
    let unitCount = units.items.size()
    var inlineUnits = InlineArray<8, WebCore.CSSUnitType>(repeating: .Unknown)
    var overflowUnits: [WebCore.CSSUnitType] = []
    if unitCount <= 8 {
        var ms = inlineUnits.mutableSpan
        for i in 0..<unitCount {
            let parsed = parseCSSUnitType(units.at(i))
            if parsed == .Unknown {
                return failTypedOMResult(.SyntaxError, "Invalid unit parameter")
            }
            ms[i] = parsed
        }
    } else {
        overflowUnits.reserveCapacity(unitCount)
        for i in 0..<unitCount {
            let parsed = parseCSSUnitType(units.at(i))
            if parsed == .Unknown {
                return failTypedOMResult(.SyntaxError, "Invalid unit parameter")
            }
            overflowUnits.append(parsed)
        }
    }
    var addends: [(value: Double, unit: WebCore.CSSUnitType)]
    switch extractSumUnitAddends(base) {
    case .ok(let items):
        addends = items
    case .noSumValue:
        return failTypedOMResult(.TypeError, "Could not create a sum value")
    case .nonUnitAddend:
        return failTypedOMResult(.TypeError, "Could not create CSSUnitValue")
    }
    if unitCount == 0 {
        addends.sort {
            unitSerializationName($0.unit).utf8.lexicographicallyPrecedes(unitSerializationName($1.unit).utf8)
        }
        var list = WebCore.CSSTypedOMNumericList()
        list.items.reserveCapacity(addends.count)
        for item in addends {
            list.append(WebCore.CSSUnitValue.create(item.value, item.unit).get())
        }
        return WebCore.cssTypedOMCreateMath(.CSSMathSum, list)
    }
    var resultList = WebCore.CSSTypedOMNumericList()
    resultList.items.reserveCapacity(unitCount)
    var remainingCount = addends.count
    let inlineSpan = inlineUnits.span
    for uIndex in 0..<unitCount {
        let targetUnit = unitCount <= 8 ? inlineSpan[uIndex] : overflowUnits[uIndex]
        var accumulated = 0.0
        var writeIdx = 0
        for i in 0..<remainingCount {
            let item = addends[i]
            if let converted = convertUnitValue(item.value, from: item.unit, to: targetUnit) {
                accumulated += converted
            } else {
                addends[writeIdx] = item
                writeIdx += 1
            }
        }
        remainingCount = writeIdx
        resultList.append(WebCore.CSSUnitValue.create(accumulated, targetUnit).get())
    }
    if remainingCount != 0 {
        return failTypedOMResult(.TypeError, "Failed to convert all values")
    }
    return WebCore.cssTypedOMCreateMath(.CSSMathSum, resultList)
}
