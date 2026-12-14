// Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSUnits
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

// MARK: - Primitive Numeric Unit Strings

/// Returns the literal table index for `CSS::unitString(AngleUnit)`.
@_expose(Cxx)
func cssPrimitiveNumericAngleUnitStringLiteralID(_ unit: WebCore.CSSUnitType) -> UInt8 {
    switch unit {
    case .Deg:
        return CSSValuesLiteralID.deg.rawValue
    case .Rad:
        return CSSValuesLiteralID.rad.rawValue
    case .Grad:
        return CSSValuesLiteralID.grad.rawValue
    case .Turn:
        return CSSValuesLiteralID.turn.rawValue
    default:
        preconditionFailure()
    }
}

/// Returns the literal table index for `CSS::unitString(LengthUnit)`.
@_expose(Cxx)
func cssPrimitiveNumericLengthUnitStringLiteralID(_ unit: WebCore.CSSUnitType) -> UInt8 {
    switch unit {
    case .Q:
        return CSSValuesLiteralID.uppercaseQ.rawValue
    case .QuirkyEm:
        return CSSValuesLiteralID.em.rawValue
    case .Px, .Cm, .Mm, .In, .Pt, .Pc,
        .Em, .Ex, .Lh, .Cap, .Ch, .Ic,
        .Rcap, .Rch, .Rem, .Rex, .Ric, .Rlh,
        .Vw, .Vh, .Vmin, .Vmax, .Vb, .Vi,
        .Svw, .Svh, .Svmin, .Svmax, .Svb, .Svi,
        .Lvw, .Lvh, .Lvmin, .Lvmax, .Lvb, .Lvi,
        .Dvw, .Dvh, .Dvmin, .Dvmax, .Dvb, .Dvi,
        .Cqw, .Cqh, .Cqi, .Cqb, .Cqmin, .Cqmax:
        return cssUnitTypeStringLiteralID(unit).rawValue
    default:
        preconditionFailure()
    }
}

/// Returns the literal table index for `CSS::unitString(TimeUnit)`.
@_expose(Cxx)
func cssPrimitiveNumericTimeUnitStringLiteralID(_ unit: WebCore.CSSUnitType) -> UInt8 {
    switch unit {
    case .S:
        return CSSValuesLiteralID.s.rawValue
    case .Ms:
        return CSSValuesLiteralID.ms.rawValue
    default:
        preconditionFailure()
    }
}

/// Returns the literal table index for `CSS::unitString(FrequencyUnit)`.
@_expose(Cxx)
func cssPrimitiveNumericFrequencyUnitStringLiteralID(_ unit: WebCore.CSSUnitType) -> UInt8 {
    switch unit {
    case .Hz:
        return CSSValuesLiteralID.hz.rawValue
    case .Khz:
        return CSSValuesLiteralID.khz.rawValue
    default:
        preconditionFailure()
    }
}

/// Returns the literal table index for `CSS::unitString(ResolutionUnit)`.
@_expose(Cxx)
func cssPrimitiveNumericResolutionUnitStringLiteralID(_ unit: WebCore.CSSUnitType) -> UInt8 {
    switch unit {
    case .Dppx:
        return CSSValuesLiteralID.dppx.rawValue
    case .X:
        return CSSValuesLiteralID.x.rawValue
    case .Dpi:
        return CSSValuesLiteralID.dpi.rawValue
    case .Dpcm:
        return CSSValuesLiteralID.dpcm.rawValue
    default:
        preconditionFailure()
    }
}
