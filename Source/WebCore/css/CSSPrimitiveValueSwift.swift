// (C) 1999-2003 Lars Knoll (knoll@kde.org)
// Copyright (C) 2004-2023 Apple Inc. All rights reserved.
// Copyright (C) 2007 Alexey Proskuryakov <ap@webkit.org>
// Copyright (C) 2024 Samuel Weinig <sam@webkit.org>
// Copyright (C) 2026 Samuel Weinig <sam@webkit.org>
// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Library General Public
// License as published by the Free Software Foundation; either
// version 2 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Library General Public License for more details.
//
// You should have received a copy of the GNU Library General Public License
// along with this library; see the file COPYING.LIB.  If not, write to
// the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
// Boston, MA 02110-1301, USA.

internal import WebCore_Private.Core.CSSValuesSwiftTypes
internal import wtf.Core.Stopwatch

// Without these, no operator in this file type-checks: WebCore's C++ operators name types these modules define.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - Static Primitive Pool Selection

/// Returns the static pool kind for `unitType`, or `.Invalid` if `unitType` is not valid for numeric `CSSPrimitiveValue::create`.
@_expose(Cxx)
func cssValuePoolKindForUnit(_ unitType: WebCore.CSSUnitType) -> WebCore.CSSValuesPoolKind {
    switch unitType {
    case .Number:
        return .Number
    case .Percentage:
        return .Percentage
    case .Px:
        return .Pixel
    default:
        // The unit becomes the tag of m_value: Calc would make `value`'s bits a CSSCalc::Value pointer, and the
        // 7-bit m_primitiveUnitType keeps only the low bits of a unit past the last enumerator.
        let isValid = unitType.rawValue <= WebCore.CSSUnitType.QuirkyEm.rawValue && unitType != .Calc
        return isValid ? .None : .Invalid
    }
}

// MARK: - Pool Index Lookup

/// Returns the static pool index for `value` in `0..<poolSize`, or `-1` if not poolable.
///
/// Rejects `-0.0` via bit-pattern equality.
@inline(always)
@_expose(Cxx)
func cssPrimitiveValuePoolIndex(_ value: Double, _ poolSize: UInt32) -> Int32 {
    // Casting to a signed integer first since casting a negative floating point value to an unsigned
    // integer is undefined behavior.
    let maxPoolSize = min(poolSize, UInt32(Int32.max))
    guard value >= 0.0 && value < Double(maxPoolSize) else {
        return -1
    }

    let index = UInt32(value)
    guard value.bitPattern == Double(index).bitPattern else {
        return -1
    }

    return Int32(bitPattern: index)
}

// MARK: - Equality, Serialization, and Hashing

/// Compares two non-calculated `CSSPrimitiveValue` numeric payloads of the same `CSSUnitType`.
/// `Unknown` never equals `Unknown`, and numeric comparison uses IEEE 754 `==` (`NaN != NaN`).
@_expose(Cxx)
func cssPrimitiveValueRawEquals(
    _ unitType: WebCore.CSSUnitType,
    _ lhs: Double,
    _ rhs: Double
) -> Bool {
    switch unitType {
    case .Unknown:
        return false
    case .Calc, .CalcPercentageWithAngle, .CalcPercentageWithLength:
        // FIXME: seems like these should be handled.
        assertionFailure()
        return false
    default:
        return lhs == rhs
    }
}

/// Returns the literal table index for serializing a non-calculated `CSSPrimitiveValue`,
/// `254` for `Integer`, or `255` for invalid/unknown unit types.
@_expose(Cxx)
func cssPrimitiveValueSerializeUnitLiteralID(_ unitType: WebCore.CSSUnitType) -> UInt8 {
    switch unitType {
    case .Integer:
        return 254
    case .QuirkyEm:
        return CSSValuesLiteralID.em.rawValue
    case .Calc, .CalcPercentageWithAngle, .CalcPercentageWithLength, .Unknown:
        return 255
    default:
        return cssUnitTypeStringLiteralID(unitType).rawValue
    }
}

/// Returns `true` when a non-`Calc`, non-`Unknown` `unitType` carries a hashable numeric payload.
@_expose(Cxx)
func cssPrimitiveValueHasNumericHash(_ unitType: WebCore.CSSUnitType) -> Bool {
    switch unitType {
    case .CalcPercentageWithAngle, .CalcPercentageWithLength:
        return false
    default:
        return true
    }
}
