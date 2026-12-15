// Copyright (C) 2010 Google Inc. All rights reserved.
// Copyright (C) 2016-2017 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
internal import WebCore_Private.Core.IDBKeyPath
internal import wtf

// IDBKeyPath ::= EMPTY_STRING | identifier ('.' identifier)*, with the identifiers of ECMA-262, over the UTF-16 code
// units of the string. A code unit is classified alone, by its general category, so a surrogate (a character beyond the
// BMP) is never an identifier character.

private func isLetterOrLetterNumber(_ category: Unicode.GeneralCategory) -> Bool {
    switch category {
    case .uppercaseLetter, .lowercaseLetter, .titlecaseLetter, .modifierLetter, .otherLetter, .letterNumber:
        true
    default:
        false
    }
}

// The system ICU classifies the private-use code points of Apple's glyph set (U+F870 to U+F8D6) as letters and as
// identifier parts, which the Unicode tables of the Swift standard library do not know. These are the code units it
// gives each class, read from u_charType's mask over every UTF-16 code unit.
private let applePrivateUseStartRanges: [ClosedRange<UInt16>] = [
    0xF882...0xF882, 0xF89A...0xF89E, 0xF8A2...0xF8A7, 0xF8B8...0xF8B8, 0xF8C1...0xF8D6,
]
private let applePrivateUsePartRanges: [ClosedRange<UInt16>] = [
    0xF870...0xF87F, 0xF882...0xF882, 0xF884...0xF89F, 0xF8A2...0xF8A7, 0xF8B8...0xF8B8, 0xF8C1...0xF8D6,
]

private func isInApplePrivateUse(_ unit: UInt16, _ ranges: [ClosedRange<UInt16>]) -> Bool {
    unit >= 0xF870 && unit <= 0xF8D6 && ranges.contains { $0.contains(unit) }
}

private func isIdentifierStartCharacter(_ unit: UInt16) -> Bool {
    if unit == 0x24 || unit == 0x5F || isInApplePrivateUse(unit, applePrivateUseStartRanges) {
        return true
    }
    guard let scalar = Unicode.Scalar(unit) else {
        return false
    }
    return isLetterOrLetterNumber(scalar.properties.generalCategory)
}

private func isIdentifierCharacter(_ unit: UInt16) -> Bool {
    // ZWNJ and ZWJ, `$` and `_`.
    if unit == 0x200C || unit == 0x200D || unit == 0x24 || unit == 0x5F || isInApplePrivateUse(unit, applePrivateUsePartRanges) {
        return true
    }
    guard let scalar = Unicode.Scalar(unit) else {
        return false
    }
    switch scalar.properties.generalCategory {
    case .nonspacingMark, .spacingMark, .decimalNumber, .connectorPunctuation:
        return true
    default:
        return isLetterOrLetterNumber(scalar.properties.generalCategory)
    }
}

/// The index after the identifier that starts at `start`, or nil when no identifier does.
private func endOfIdentifier(_ units: ContiguousArray<UInt16>, from start: Int) -> Int? {
    guard start < units.count, isIdentifierStartCharacter(units[start]) else {
        return nil
    }
    var end = start + 1
    while end < units.count, isIdentifierCharacter(units[end]) {
        end += 1
    }
    return end
}

extension WebCore {
    /// The elements of a key path and the first error in it.
    ///
    /// Parsing stops at an error and keeps the elements parsed before it. A null String is the empty path.
    @cxx
    @implementation
    public static func parseIDBKeyPath(_ keyPath: WTF.String) -> WebCore.IDBKeyPathParseResult {
        let units = memoryIDBKeyCodeUnits(keyPath) ?? ContiguousArray<UInt16>()
        var result = WebCore.IDBKeyPathParseResult()
        result.error = .None
        var position = 0
        // Start => {Identifier, End}; Identifier => {Dot, End}; Dot => {Identifier}.
        if position == units.count {
            return result
        }
        guard var end = endOfIdentifier(units, from: position) else {
            result.error = .Start
            return result
        }
        while true {
            result.elements.append(consuming: WTF.String(units.span.extracting(position..<end)))
            position = end
            if position == units.count {
                return result
            }
            guard units[position] == 0x2E else {
                result.error = .Identifier
                return result
            }
            position += 1
            guard let next = endOfIdentifier(units, from: position) else {
                result.error = .Dot
                return result
            }
            end = next
        }
    }
}
