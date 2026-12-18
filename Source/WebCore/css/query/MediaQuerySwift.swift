// Copyright (C) 2022-2026 Apple Inc. All rights reserved.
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

internal import Synchronization
internal import WebCore_Private.Core.CSSCalcSwiftTypes
internal import WebCore_Private.Core.CSSParserToken
internal import WebCore_Private.Core.CSSPropertyConsumerSwiftTypes
internal import WebCore_Private.Core.CSSSelectorSwiftInterop
internal import WebCore_Private.Core.GenericMediaQueryTypes
internal import WebCore_Private.Core.MediaQuery
internal import wtf
internal import wtf.Core.Stopwatch

#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

enum GenericMQFeatureId: UInt8, Equatable, Sendable {
    case none = 0
    case animation
    case anyHover
    case anyPointer
    case aspectRatio
    case color
    case colorGamut
    case colorIndex
    case deviceAspectRatio
    case deviceHeight
    case devicePixelRatio
    case devicePosture
    case deviceWidth
    case displayMode
    case dynamicRange
    case forcedColors
    case grid
    case height
    case horizontalViewportSegments
    case hover
    case invertedColors
    case monochrome
    case orientation
    case overflowBlock
    case overflowInline
    case pointer
    case prefersColorScheme
    case prefersContrast
    case prefersDarkInterface
    case prefersReducedMotion
    case resolution
    case scan
    case scripting
    case transform2d
    case transform3d
    case transition
    case update
    case verticalViewportSegments
    case videoPlayableInline
    case width
}

enum GenericMQLogicalOp: UInt8, Equatable {
    case and = 0
    case or = 1
    case not = 2
}

enum GenericMQComparisonOp: UInt8, Equatable {
    case lessThan = 0
    case lessThanOrEqual = 1
    case equal = 2
    case greaterThan = 3
    case greaterThanOrEqual = 4
    case none = 5

    static func compare<T: Comparable>(_ op: GenericMQComparisonOp, _ lhs: T, _ rhs: T) -> Bool {
        switch op {
        case .lessThan: return lhs < rhs
        case .lessThanOrEqual: return lhs <= rhs
        case .equal: return lhs == rhs
        case .greaterThan: return lhs > rhs
        case .greaterThanOrEqual: return lhs >= rhs
        case .none: return false
        }
    }

    static func isConsistentThreeWay(_ first: GenericMQComparisonOp, _ second: GenericMQComparisonOp) -> Bool {
        let firstLess = (first == .lessThan || first == .lessThanOrEqual)
        let secondLess = (second == .lessThan || second == .lessThanOrEqual)
        let firstGreater = (first == .greaterThan || first == .greaterThanOrEqual)
        let secondGreater = (second == .greaterThan || second == .greaterThanOrEqual)
        return (firstLess && secondLess) || (firstGreater && secondGreater)
    }
}

enum GenericMQSyntax: UInt8, Equatable {
    case boolean = 0
    case plain = 1
    case range = 2
}

enum GenericMQEvalResult: UInt8, Equatable {
    case isFalse = 0
    case isTrue = 1
    case unknown = 2

    init(_ boolean: Bool) {
        self = boolean ? .isTrue : .isFalse
    }

    var negated: GenericMQEvalResult {
        switch self {
        case .isTrue: return .isFalse
        case .isFalse: return .isTrue
        case .unknown: return .unknown
        }
    }

    static func kleeneRangeAnd(_ lhs: GenericMQEvalResult, _ rhs: GenericMQEvalResult) -> GenericMQEvalResult {
        if lhs == .unknown || rhs == .unknown {
            return .unknown
        }
        if lhs == .isTrue && rhs == .isTrue {
            return .isTrue
        }
        return .isFalse
    }
}

struct GenericMQDynamicDeps: OptionSet, Equatable {
    let rawValue: UInt8

    static let viewport = GenericMQDynamicDeps(rawValue: 1 << 0)
    static let appearance = GenericMQDynamicDeps(rawValue: 1 << 1)
    static let accessibility = GenericMQDynamicDeps(rawValue: 1 << 2)
}

enum GenericMQLengthUnit: UInt16, Equatable {
    case px = 1
    case cm = 2
    case mm = 3
    case q = 4
    case inch = 5
    case pt = 6
    case pc = 7
    case em = 8
    case rem = 9
    case ex = 10
    case rex = 11
    case cap = 12
    case rcap = 13
    case ch = 14
    case rch = 15
    case ic = 16
    case ric = 17
    case lh = 18
    case rlh = 19
    case vw = 20
    case vh = 21
    case vmin = 22
    case vmax = 23
    case vi = 24
    case vb = 25
    case svw = 26
    case svh = 27
    case svmin = 28
    case svmax = 29
    case svi = 30
    case svb = 31
    case lvw = 32
    case lvh = 33
    case lvmin = 34
    case lvmax = 35
    case lvi = 36
    case lvb = 37
    case dvw = 38
    case dvh = 39
    case dvmin = 40
    case dvmax = 41
    case dvi = 42
    case dvb = 43
    case cqw = 44
    case cqh = 45
    case cqi = 46
    case cqb = 47
    case cqmin = 48
    case cqmax = 49

    init?(unitNameLower: Swift.String) {
        let span = unitNameLower.utf8Span.span
        guard let matched = Self.fromUTF8(span, start: 0, end: span.count) else {
            return nil
        }
        self = matched
    }

    static func fromUTF8(_ bytes: Span<UInt8>, start: Int, end: Int) -> GenericMQLengthUnit? {
        let len = end - start
        switch len {
        case 1:
            return mqLowerASCII(bytes[start]) == 0x71 ? .q : nil
        case 2:
            let b0 = mqLowerASCII(bytes[start])
            let b1 = mqLowerASCII(bytes[start + 1])
            switch (b0, b1) {
            case (0x70, 0x78): return .px
            case (0x65, 0x6D): return .em
            case (0x76, 0x77): return .vw
            case (0x76, 0x68): return .vh
            case (0x63, 0x6D): return .cm
            case (0x6D, 0x6D): return .mm
            case (0x69, 0x6E): return .inch
            case (0x70, 0x74): return .pt
            case (0x70, 0x63): return .pc
            case (0x65, 0x78): return .ex
            case (0x63, 0x68): return .ch
            case (0x69, 0x63): return .ic
            case (0x6C, 0x68): return .lh
            case (0x76, 0x69): return .vi
            case (0x76, 0x62): return .vb
            default: return nil
            }
        case 3:
            let b0 = mqLowerASCII(bytes[start])
            let b1 = mqLowerASCII(bytes[start + 1])
            let b2 = mqLowerASCII(bytes[start + 2])
            switch b0 {
            case 0x72:
                switch (b1, b2) {
                case (0x65, 0x6D): return .rem
                case (0x65, 0x78): return .rex
                case (0x63, 0x68): return .rch
                case (0x69, 0x63): return .ric
                case (0x6C, 0x68): return .rlh
                default: return nil
                }
            case 0x63:
                if b1 == 0x61 && b2 == 0x70 { return .cap }
                guard b1 == 0x71 else { return nil }
                switch b2 {
                case 0x77: return .cqw
                case 0x68: return .cqh
                case 0x69: return .cqi
                case 0x62: return .cqb
                default: return nil
                }
            case 0x73:
                guard b1 == 0x76 else { return nil }
                switch b2 {
                case 0x77: return .svw
                case 0x68: return .svh
                case 0x69: return .svi
                case 0x62: return .svb
                default: return nil
                }
            case 0x6C:
                guard b1 == 0x76 else { return nil }
                switch b2 {
                case 0x77: return .lvw
                case 0x68: return .lvh
                case 0x69: return .lvi
                case 0x62: return .lvb
                default: return nil
                }
            case 0x64:
                guard b1 == 0x76 else { return nil }
                switch b2 {
                case 0x77: return .dvw
                case 0x68: return .dvh
                case 0x69: return .dvi
                case 0x62: return .dvb
                default: return nil
                }
            default:
                return nil
            }
        case 4:
            let b0 = mqLowerASCII(bytes[start])
            let b1 = mqLowerASCII(bytes[start + 1])
            let b2 = mqLowerASCII(bytes[start + 2])
            let b3 = mqLowerASCII(bytes[start + 3])
            if b0 == 0x72 && b1 == 0x63 && b2 == 0x61 && b3 == 0x70 { return .rcap }
            if b0 == 0x76 && b1 == 0x6D {
                if b2 == 0x69 && b3 == 0x6E { return .vmin }
                if b2 == 0x61 && b3 == 0x78 { return .vmax }
            }
            return nil
        case 5:
            let b0 = mqLowerASCII(bytes[start])
            let b1 = mqLowerASCII(bytes[start + 1])
            let b2 = mqLowerASCII(bytes[start + 2])
            let b3 = mqLowerASCII(bytes[start + 3])
            let b4 = mqLowerASCII(bytes[start + 4])
            guard b2 == 0x6D else { return nil }
            let isMin = (b3 == 0x69 && b4 == 0x6E)
            let isMax = (b3 == 0x61 && b4 == 0x78)
            guard isMin || isMax else { return nil }
            switch (b0, b1) {
            case (0x73, 0x76): return isMin ? .svmin : .svmax
            case (0x6C, 0x76): return isMin ? .lvmin : .lvmax
            case (0x64, 0x76): return isMin ? .dvmin : .dvmax
            case (0x63, 0x71): return isMin ? .cqmin : .cqmax
            default: return nil
            }
        default:
            return nil
        }
    }

    var cssUnitText: Swift.String {
        switch self {
        case .px: return "px"
        case .cm: return "cm"
        case .mm: return "mm"
        case .q: return "q"
        case .inch: return "in"
        case .pt: return "pt"
        case .pc: return "pc"
        case .em: return "em"
        case .rem: return "rem"
        case .ex: return "ex"
        case .rex: return "rex"
        case .cap: return "cap"
        case .rcap: return "rcap"
        case .ch: return "ch"
        case .rch: return "rch"
        case .ic: return "ic"
        case .ric: return "ric"
        case .lh: return "lh"
        case .rlh: return "rlh"
        case .vw: return "vw"
        case .vh: return "vh"
        case .vmin: return "vmin"
        case .vmax: return "vmax"
        case .vi: return "vi"
        case .vb: return "vb"
        case .svw: return "svw"
        case .svh: return "svh"
        case .svmin: return "svmin"
        case .svmax: return "svmax"
        case .svi: return "svi"
        case .svb: return "svb"
        case .lvw: return "lvw"
        case .lvh: return "lvh"
        case .lvmin: return "lvmin"
        case .lvmax: return "lvmax"
        case .lvi: return "lvi"
        case .lvb: return "lvb"
        case .dvw: return "dvw"
        case .dvh: return "dvh"
        case .dvmin: return "dvmin"
        case .dvmax: return "dvmax"
        case .dvi: return "dvi"
        case .dvb: return "dvb"
        case .cqw: return "cqw"
        case .cqh: return "cqh"
        case .cqi: return "cqi"
        case .cqb: return "cqb"
        case .cqmin: return "cqmin"
        case .cqmax: return "cqmax"
        }
    }

    var canonicalPixelsFactor: Double? {
        switch self {
        case .px: return 1.0
        case .cm: return 96.0 / 2.54
        case .mm: return 96.0 / 25.4
        case .q: return 96.0 / 101.6
        case .inch: return 96.0
        case .pt: return 96.0 / 72.0
        case .pc: return 96.0 / 6.0
        default: return nil
        }
    }
}

enum GenericMQResolutionUnit: UInt16, Equatable {
    case dppx = 1
    case x = 2
    case dpi = 3
    case dpcm = 4

    init?(unitNameLower: Swift.String) {
        let span = unitNameLower.utf8Span.span
        guard let matched = Self.fromUTF8(span, start: 0, end: span.count) else {
            return nil
        }
        self = matched
    }

    static func fromUTF8(_ bytes: Span<UInt8>, start: Int, end: Int) -> GenericMQResolutionUnit? {
        switch end - start {
        case 1:
            return mqLowerASCII(bytes[start]) == 0x78 ? .x : nil
        case 3:
            if mqLowerASCII(bytes[start]) == 0x64
                && mqLowerASCII(bytes[start + 1]) == 0x70
                && mqLowerASCII(bytes[start + 2]) == 0x69
            {
                return .dpi
            }
            return nil
        case 4:
            guard mqLowerASCII(bytes[start]) == 0x64 && mqLowerASCII(bytes[start + 1]) == 0x70 else {
                return nil
            }
            let b2 = mqLowerASCII(bytes[start + 2])
            let b3 = mqLowerASCII(bytes[start + 3])
            if b2 == 0x70 && b3 == 0x78 { return .dppx }
            if b2 == 0x63 && b3 == 0x6D { return .dpcm }
            return nil
        default:
            return nil
        }
    }

    var cssUnitText: Swift.String {
        switch self {
        case .dppx: return "dppx"
        case .x: return "x"
        case .dpi: return "dpi"
        case .dpcm: return "dpcm"
        }
    }

    var dppxFactor: Double {
        switch self {
        case .dppx, .x: return 1.0
        case .dpi: return 1.0 / 96.0
        case .dpcm: return 2.54 / 96.0
        }
    }
}

enum GenericMQCalcCategory: UInt8, Equatable {
    case integer = 0
    case number = 1
    case length = 2
    case resolution = 3
    case percentage = 4
    case angle = 5
    case time = 6
}

indirect enum GenericMQCalcExpr: Equatable {
    case number(Double, isInteger: Bool)
    case length(Double, GenericMQLengthUnit)
    case resolution(Double, GenericMQResolutionUnit)
    case percentage(Double)
    case env(name: Swift.String, fallback: GenericMQCalcExpr?)
    case negate(GenericMQCalcExpr)
    case sum([GenericMQCalcExpr])
    case product([GenericMQCalcExpr])
    case invert(GenericMQCalcExpr)
    case min([GenericMQCalcExpr], GenericMQCalcCategory)
    case max([GenericMQCalcExpr], GenericMQCalcCategory)
    case clamp(min: GenericMQCalcExpr?, val: GenericMQCalcExpr, max: GenericMQCalcExpr?, GenericMQCalcCategory)
    case sign(GenericMQCalcExpr)
    case abs(GenericMQCalcExpr, GenericMQCalcCategory)
}

enum GenericMQNumericAtom: Equatable {
    case raw(Double)
    case calc(GenericMQCalcExpr)
}

enum GenericMQValue: Equatable {
    case keyword(valueId: UInt16)
    case integer(GenericMQNumericAtom)
    case number(GenericMQNumericAtom)
    case length(Double, GenericMQLengthUnit)
    case lengthCalc(GenericMQCalcExpr)
    case resolution(Double, GenericMQResolutionUnit)
    case resolutionCalc(GenericMQCalcExpr)
    case ratio(numerator: GenericMQNumericAtom, denominator: GenericMQNumericAtom)
}

struct GenericMQComparison: Equatable {
    var op: GenericMQComparisonOp
    var value: GenericMQValue
}

struct GenericMQFeature: Equatable {
    var featureId: GenericMQFeatureId
    var syntax: GenericMQSyntax
    var leftComparison: GenericMQComparison?
    var rightComparison: GenericMQComparison?
}

enum GenericMQNode: Equatable {
    case condition(GenericMQCondition)
    case feature(GenericMQFeature)
    case generalEnclosed(name: Swift.String, text: Swift.String)
}

struct GenericMQCondition: Equatable {
    var logicalOp: GenericMQLogicalOp = .and
    var queries: [GenericMQNode] = []
}

enum MediaQueryPrefixKind: UInt8, Equatable {
    case not = 0
    case only = 1
}

struct ParsedMediaQuery: Equatable {
    var prefix: MediaQueryPrefixKind?
    var mediaType: Swift.String = ""
    var condition: GenericMQCondition?

    static var notAll: ParsedMediaQuery {
        ParsedMediaQuery(prefix: .not, mediaType: "all", condition: nil)
    }
}

struct GenericMQParserContext: Equatable {
    var isUASheet: Bool = false
    var useSystemAppearance: Bool = false
    var viewportSegmentsAPIEnabled: Bool = false
}

enum GenericMQTokenKind: UInt8, Equatable {
    case ident = 0
    case function = 1
    case atKeyword = 2
    case hash = 3
    case string = 4
    case badString = 5
    case url = 6
    case badUrl = 7
    case delimiter = 8
    case number = 9
    case percentage = 10
    case dimension = 11
    case whitespace = 12
    case cdo = 13
    case cdc = 14
    case colon = 15
    case semicolon = 16
    case comma = 17
    case leftParen = 18
    case rightParen = 19
    case leftBracket = 20
    case rightBracket = 21
    case leftBrace = 22
    case rightBrace = 23
}

enum GenericMQBlockType: UInt8, Equatable {
    case notBlock = 0
    case blockStart = 1
    case blockEnd = 2
}

@inline(always)
private func mqLowerASCII(_ b: UInt8) -> UInt8 {
    (b >= 0x41 && b <= 0x5A) ? (b &+ 0x20) : b
}

@inline(always)
private func mqAppendUTF8Scalar(_ scalar: UnicodeScalar, into out: inout [UInt8]) {
    let v = scalar.value
    if v < 0x80 {
        out.append(UInt8(truncatingIfNeeded: v))
    } else if v < 0x800 {
        out.append(0xC0 | UInt8(truncatingIfNeeded: v >> 6))
        out.append(0x80 | UInt8(truncatingIfNeeded: v & 0x3F))
    } else if v < 0x10000 {
        out.append(0xE0 | UInt8(truncatingIfNeeded: v >> 12))
        out.append(0x80 | UInt8(truncatingIfNeeded: (v >> 6) & 0x3F))
        out.append(0x80 | UInt8(truncatingIfNeeded: v & 0x3F))
    } else {
        out.append(0xF0 | UInt8(truncatingIfNeeded: v >> 18))
        out.append(0x80 | UInt8(truncatingIfNeeded: (v >> 12) & 0x3F))
        out.append(0x80 | UInt8(truncatingIfNeeded: (v >> 6) & 0x3F))
        out.append(0x80 | UInt8(truncatingIfNeeded: v & 0x3F))
    }
}

@inline(always)
private func mqExactPow10(_ exp: Int) -> Double {
    switch exp {
    case 0: return 1.0
    case 1: return 10.0
    case 2: return 100.0
    case 3: return 1_000.0
    case 4: return 10_000.0
    case 5: return 100_000.0
    case 6: return 1_000_000.0
    case 7: return 10_000_000.0
    case 8: return 100_000_000.0
    case 9: return 1_000_000_000.0
    case 10: return 10_000_000_000.0
    case 11: return 100_000_000_000.0
    case 12: return 1_000_000_000_000.0
    case 13: return 10_000_000_000_000.0
    case 14: return 100_000_000_000_000.0
    case 15: return 1_000_000_000_000_000.0
    default: return 1.0
    }
}

struct GenericMQToken: Equatable, BitwiseCopyable {
    static let flagIsInteger: UInt8 = 1 << 0
    static let flagHasExplicitSign: UInt8 = 1 << 1
    static let flagHasEscapedIdent: UInt8 = 1 << 2

    var kind: GenericMQTokenKind
    var blockType: GenericMQBlockType = .notBlock
    var flags: UInt8 = 0
    var reserved: UInt8 = 0
    var delimiterScalar: UInt32 = 0
    var utf8Start: Int32 = 0
    var utf8End: Int32 = 0
    var identStart: Int32 = 0
    var identEnd: Int32 = 0
    var numericValue: Double = 0

    var isInteger: Bool { (flags & Self.flagIsInteger) != 0 }
    var hasExplicitSign: Bool { (flags & Self.flagHasExplicitSign) != 0 }
    var hasEscapedIdent: Bool { (flags & Self.flagHasEscapedIdent) != 0 }
}

enum GenericMQTokenizer {
    @inline(always)
    static func isASCIIDigit(_ b: UInt8) -> Bool {
        b >= 0x30 && b <= 0x39
    }

    @inline(always)
    static func isASCIIHexDigit(_ b: UInt8) -> Bool {
        (b >= 0x30 && b <= 0x39) || (b >= 0x41 && b <= 0x46) || (b >= 0x61 && b <= 0x66)
    }

    @inline(always)
    static func hexValue(_ b: UInt8) -> UInt32 {
        if b >= 0x30 && b <= 0x39 { return UInt32(b - 0x30) }
        if b >= 0x41 && b <= 0x46 { return UInt32(b - 0x41 + 10) }
        return UInt32(b - 0x61 + 10)
    }

    @inline(always)
    static func isCSSWhitespace(_ b: UInt8) -> Bool {
        b == 0x20 || b == 0x09 || b == 0x0A || b == 0x0D || b == 0x0C
    }

    @inline(always)
    static func isCSSNewline(_ b: UInt8) -> Bool {
        b == 0x0A || b == 0x0D || b == 0x0C
    }

    @inline(always)
    static func isIdentStartByte(_ b: UInt8) -> Bool {
        (b >= 0x41 && b <= 0x5A) || (b >= 0x61 && b <= 0x7A) || b == 0x5F || b >= 0x80
    }

    @inline(always)
    static func isIdentByte(_ b: UInt8) -> Bool {
        isIdentStartByte(b) || isASCIIDigit(b) || b == 0x2D
    }

    static func asciiLowercased(_ s: Swift.String) -> Swift.String {
        let span = s.utf8Span.span
        var needsChange = false
        for i in span.indices where span[i] >= 0x41 && span[i] <= 0x5A {
            needsChange = true
            break
        }
        if !needsChange {
            return s
        }
        var bytes: [UInt8] = []
        bytes.reserveCapacity(span.count)
        for i in span.indices {
            bytes.append(mqLowerASCII(span[i]))
        }
        return Swift.String(decoding: bytes, as: Unicode.UTF8.self)
    }

    private static func isValidEscape(_ bytes: Span<UInt8>, at index: Int) -> Bool {
        guard index + 1 < bytes.count, bytes[index] == 0x5C else {
            return false
        }
        return !isCSSNewline(bytes[index + 1])
    }

    private static func wouldStartIdentSequence(_ bytes: Span<UInt8>, at index: Int) -> Bool {
        guard index < bytes.count else { return false }
        let b0 = bytes[index]
        if b0 == 0x2D {
            guard index + 1 < bytes.count else { return false }
            let b1 = bytes[index + 1]
            if isIdentStartByte(b1) || b1 == 0x2D {
                return true
            }
            return isValidEscape(bytes, at: index + 1)
        }
        if isIdentStartByte(b0) {
            return true
        }
        return isValidEscape(bytes, at: index)
    }

    private static func wouldStartNumber(_ bytes: Span<UInt8>, at index: Int) -> Bool {
        guard index < bytes.count else { return false }
        let b0 = bytes[index]
        if b0 == 0x2B || b0 == 0x2D {
            guard index + 1 < bytes.count else { return false }
            let b1 = bytes[index + 1]
            if isASCIIDigit(b1) { return true }
            if b1 == 0x2E && index + 2 < bytes.count && isASCIIDigit(bytes[index + 2]) {
                return true
            }
            return false
        }
        if b0 == 0x2E {
            return index + 1 < bytes.count && isASCIIDigit(bytes[index + 1])
        }
        return isASCIIDigit(b0)
    }

    private struct UTF8ChunkIterator: IteratorProtocol {
        var b0: UInt8
        var b1: UInt8
        var b2: UInt8
        var b3: UInt8
        var len: UInt8
        var idx: UInt8 = 0

        mutating func next() -> UInt8? {
            guard idx < len else { return nil }
            defer { idx &+= 1 }
            switch idx {
            case 0: return b0
            case 1: return b1
            case 2: return b2
            default: return b3
            }
        }
    }

    private static func consumeUTF8Scalar(_ bytes: Span<UInt8>, _ index: inout Int) -> UnicodeScalar {
        let b0 = bytes[index]
        if b0 == 0 {
            index += 1
            return "\u{FFFD}"
        }
        if b0 == 0x0D {
            index += 1
            if index < bytes.count && bytes[index] == 0x0A {
                index += 1
            }
            return "\n"
        }
        if b0 == 0x0C {
            index += 1
            return "\n"
        }
        if b0 < 0x80 {
            index += 1
            return UnicodeScalar(b0)
        }
        let rem = bytes.count - index
        var iter = UTF8ChunkIterator(
            b0: b0,
            b1: rem > 1 ? bytes[index + 1] : 0,
            b2: rem > 2 ? bytes[index + 2] : 0,
            b3: rem > 3 ? bytes[index + 3] : 0,
            len: UInt8(min(4, rem))
        )
        var dec = Unicode.UTF8()
        switch dec.decode(&iter) {
        case .scalarValue(let scalar):
            index += scalar.utf8.count
            return scalar
        case .emptyInput, .error:
            index += 1
            return "\u{FFFD}"
        }
    }

    private static func consumeEscape(_ bytes: Span<UInt8>, _ index: inout Int) -> UnicodeScalar {
        index += 1
        guard index < bytes.count else {
            return "\u{FFFD}"
        }
        if isASCIIHexDigit(bytes[index]) {
            var codePoint: UInt32 = 0
            var count = 0
            while index < bytes.count && count < 6 && isASCIIHexDigit(bytes[index]) {
                codePoint = (codePoint << 4) | hexValue(bytes[index])
                index += 1
                count += 1
            }
            if index < bytes.count && isCSSWhitespace(bytes[index]) {
                if bytes[index] == 0x0D && index + 1 < bytes.count && bytes[index + 1] == 0x0A {
                    index += 2
                } else {
                    index += 1
                }
            }
            if codePoint == 0 || codePoint > 0x10FFFF || (codePoint >= 0xD800 && codePoint <= 0xDFFF) {
                return "\u{FFFD}"
            }
            return UnicodeScalar(codePoint) ?? "\u{FFFD}"
        }
        return consumeUTF8Scalar(bytes, &index)
    }

    private static func consumeIdentSpan(
        _ bytes: Span<UInt8>,
        _ index: inout Int,
        escapedStrings: inout [Swift.String]
    ) -> (identStart: Int32, identEnd: Int32, hasEscape: Bool) {
        let start = index
        while index < bytes.count && isIdentByte(bytes[index]) {
            index += 1
        }
        if index >= bytes.count || !isValidEscape(bytes, at: index) {
            return (Int32(start), Int32(index), false)
        }
        var out: [UInt8] = []
        out.reserveCapacity(min(bytes.count - start, 64))
        for k in start..<index {
            out.append(bytes[k])
        }
        while index < bytes.count {
            let b = bytes[index]
            if isIdentByte(b) {
                mqAppendUTF8Scalar(consumeUTF8Scalar(bytes, &index), into: &out)
            } else if isValidEscape(bytes, at: index) {
                mqAppendUTF8Scalar(consumeEscape(bytes, &index), into: &out)
            } else {
                break
            }
        }
        let escIdx = Int32(escapedStrings.count)
        escapedStrings.append(Swift.String(decoding: out, as: Unicode.UTF8.self))
        return (escIdx, 0, true)
    }

    private static func consumeNumber(
        _ bytes: Span<UInt8>,
        _ index: inout Int
    ) -> (value: Double, isInteger: Bool, hasSign: Bool) {
        let start = index
        var isInt = true
        var hasSign = false
        var isNegative = false
        if index < bytes.count && (bytes[index] == 0x2B || bytes[index] == 0x2D) {
            hasSign = true
            isNegative = (bytes[index] == 0x2D)
            index += 1
        }
        var mantissa: UInt64 = 0
        var sigDigits = 0
        var fracDigits = 0
        var overflowDigits = false
        while index < bytes.count && isASCIIDigit(bytes[index]) {
            let d = UInt64(bytes[index] - 0x30)
            if mantissa != 0 || d != 0 {
                sigDigits += 1
                if sigDigits <= 15 {
                    mantissa = mantissa * 10 + d
                } else {
                    overflowDigits = true
                }
            }
            index += 1
        }
        if index + 1 < bytes.count && bytes[index] == 0x2E && isASCIIDigit(bytes[index + 1]) {
            isInt = false
            index += 1
            while index < bytes.count && isASCIIDigit(bytes[index]) {
                let d = UInt64(bytes[index] - 0x30)
                fracDigits += 1
                if mantissa != 0 || d != 0 {
                    sigDigits += 1
                    if sigDigits <= 15 {
                        mantissa = mantissa * 10 + d
                    } else {
                        overflowDigits = true
                    }
                }
                index += 1
            }
        }
        var hasExponent = false
        if index + 1 < bytes.count && (bytes[index] == 0x65 || bytes[index] == 0x45) {
            let expStart = index + 1
            if isASCIIDigit(bytes[expStart]) {
                isInt = false
                hasExponent = true
                index = expStart + 1
                while index < bytes.count && isASCIIDigit(bytes[index]) {
                    index += 1
                }
            } else if (bytes[expStart] == 0x2B || bytes[expStart] == 0x2D)
                && expStart + 1 < bytes.count && isASCIIDigit(bytes[expStart + 1])
            {
                isInt = false
                hasExponent = true
                index = expStart + 2
                while index < bytes.count && isASCIIDigit(bytes[index]) {
                    index += 1
                }
            }
        }
        if !overflowDigits && !hasExponent && fracDigits <= 15 {
            var val = Double(mantissa)
            if fracDigits > 0 {
                val /= mqExactPow10(fracDigits)
            }
            if isNegative {
                val = -val
            }
            return (val, isInt, hasSign)
        }
        var numBytes: [UInt8] = []
        numBytes.reserveCapacity(index - start)
        for k in start..<index {
            numBytes.append(bytes[k])
        }
        let repr = Swift.String(decoding: numBytes, as: Unicode.UTF8.self)
        let parsed = Double(repr) ?? 0.0
        return (parsed, isInt, hasSign)
    }

    private static func consumeStringToken(
        _ bytes: Span<UInt8>,
        _ index: inout Int,
        quote: UInt8
    ) -> GenericMQToken {
        index += 1
        while index < bytes.count {
            let b = bytes[index]
            if b == quote {
                index += 1
                return GenericMQToken(kind: .string)
            }
            if isCSSNewline(b) {
                return GenericMQToken(kind: .badString)
            }
            if b == 0x5C {
                if index + 1 >= bytes.count {
                    index += 1
                    break
                }
                if isCSSNewline(bytes[index + 1]) {
                    index += 1
                    if bytes[index] == 0x0D && index + 1 < bytes.count && bytes[index + 1] == 0x0A {
                        index += 2
                    } else {
                        index += 1
                    }
                } else {
                    _ = consumeEscape(bytes, &index)
                }
            } else {
                _ = consumeUTF8Scalar(bytes, &index)
            }
        }
        return GenericMQToken(kind: .string)
    }

    private static func consumeBadUrlRemnants(_ bytes: Span<UInt8>, _ index: inout Int) {
        while index < bytes.count {
            if bytes[index] == 0x29 {
                index += 1
                return
            }
            if isValidEscape(bytes, at: index) {
                _ = consumeEscape(bytes, &index)
            } else {
                _ = consumeUTF8Scalar(bytes, &index)
            }
        }
    }

    private static func consumeUnquotedUrl(
        _ bytes: Span<UInt8>,
        _ index: inout Int
    ) -> GenericMQToken {
        while index < bytes.count && isCSSWhitespace(bytes[index]) {
            index += 1
        }
        while index < bytes.count {
            let b = bytes[index]
            if b == 0x29 {
                index += 1
                return GenericMQToken(kind: .url)
            }
            if isCSSWhitespace(b) {
                while index < bytes.count && isCSSWhitespace(bytes[index]) {
                    index += 1
                }
                if index >= bytes.count {
                    return GenericMQToken(kind: .url)
                }
                if bytes[index] == 0x29 {
                    index += 1
                    return GenericMQToken(kind: .url)
                }
                consumeBadUrlRemnants(bytes, &index)
                return GenericMQToken(kind: .badUrl)
            }
            if b == 0x22 || b == 0x27 || b == 0x28 || b <= 0x1F || b == 0x7F {
                consumeBadUrlRemnants(bytes, &index)
                return GenericMQToken(kind: .badUrl)
            }
            if b == 0x5C {
                guard isValidEscape(bytes, at: index) else {
                    consumeBadUrlRemnants(bytes, &index)
                    return GenericMQToken(kind: .badUrl)
                }
                _ = consumeEscape(bytes, &index)
            } else {
                _ = consumeUTF8Scalar(bytes, &index)
            }
        }
        return GenericMQToken(kind: .url)
    }

    static func tokenizeWithEscapes(
        _ bytes: Span<UInt8>
    ) -> (tokens: [GenericMQToken], escapedStrings: [Swift.String]) {
        var tokens: [GenericMQToken] = []
        tokens.reserveCapacity(max(8, bytes.count >> 2))
        var escapedStrings: [Swift.String] = []
        escapedStrings.reserveCapacity(2)
        var blockStack: [GenericMQTokenKind] = []
        blockStack.reserveCapacity(8)
        var i = 0

        while i < bytes.count {
            if i + 1 < bytes.count && bytes[i] == 0x2F && bytes[i + 1] == 0x2A {
                i += 2
                while i + 1 < bytes.count && !(bytes[i] == 0x2A && bytes[i + 1] == 0x2F) {
                    i += 1
                }
                i = min(i + 2, bytes.count)
                continue
            }

            let tokStart = Int32(i)
            let b = bytes[i]

            if isCSSWhitespace(b) {
                i += 1
                while i < bytes.count && isCSSWhitespace(bytes[i]) {
                    i += 1
                }
                tokens.append(
                    GenericMQToken(kind: .whitespace, utf8Start: tokStart, utf8End: Int32(i))
                )
                continue
            }

            if b == 0x28 {
                i += 1
                blockStack.append(.rightParen)
                tokens.append(
                    GenericMQToken(
                        kind: .leftParen,
                        blockType: .blockStart,
                        utf8Start: tokStart,
                        utf8End: Int32(i)
                    )
                )
                continue
            }
            if b == 0x29 {
                i += 1
                let bt: GenericMQBlockType
                if blockStack.last == .rightParen {
                    _ = blockStack.popLast()
                    bt = .blockEnd
                } else {
                    bt = .notBlock
                }
                tokens.append(
                    GenericMQToken(
                        kind: .rightParen,
                        blockType: bt,
                        utf8Start: tokStart,
                        utf8End: Int32(i)
                    )
                )
                continue
            }
            if b == 0x3A {
                i += 1
                tokens.append(GenericMQToken(kind: .colon, utf8Start: tokStart, utf8End: Int32(i)))
                continue
            }
            if b == 0x2C {
                i += 1
                tokens.append(GenericMQToken(kind: .comma, utf8Start: tokStart, utf8End: Int32(i)))
                continue
            }
            if b == 0x3B {
                i += 1
                tokens.append(GenericMQToken(kind: .semicolon, utf8Start: tokStart, utf8End: Int32(i)))
                continue
            }
            if b == 0x5B {
                i += 1
                blockStack.append(.rightBracket)
                tokens.append(
                    GenericMQToken(
                        kind: .leftBracket,
                        blockType: .blockStart,
                        utf8Start: tokStart,
                        utf8End: Int32(i)
                    )
                )
                continue
            }
            if b == 0x5D {
                i += 1
                let bt: GenericMQBlockType
                if blockStack.last == .rightBracket {
                    _ = blockStack.popLast()
                    bt = .blockEnd
                } else {
                    bt = .notBlock
                }
                tokens.append(
                    GenericMQToken(
                        kind: .rightBracket,
                        blockType: bt,
                        utf8Start: tokStart,
                        utf8End: Int32(i)
                    )
                )
                continue
            }
            if b == 0x7B {
                i += 1
                blockStack.append(.rightBrace)
                tokens.append(
                    GenericMQToken(
                        kind: .leftBrace,
                        blockType: .blockStart,
                        utf8Start: tokStart,
                        utf8End: Int32(i)
                    )
                )
                continue
            }
            if b == 0x7D {
                i += 1
                let bt: GenericMQBlockType
                if blockStack.last == .rightBrace {
                    _ = blockStack.popLast()
                    bt = .blockEnd
                } else {
                    bt = .notBlock
                }
                tokens.append(
                    GenericMQToken(
                        kind: .rightBrace,
                        blockType: bt,
                        utf8Start: tokStart,
                        utf8End: Int32(i)
                    )
                )
                continue
            }

            if wouldStartNumber(bytes, at: i) {
                let num = consumeNumber(bytes, &i)
                var baseFlags: UInt8 = 0
                if num.isInteger { baseFlags |= GenericMQToken.flagIsInteger }
                if num.hasSign { baseFlags |= GenericMQToken.flagHasExplicitSign }
                if wouldStartIdentSequence(bytes, at: i) {
                    let unitSpan = consumeIdentSpan(bytes, &i, escapedStrings: &escapedStrings)
                    if unitSpan.hasEscape { baseFlags |= GenericMQToken.flagHasEscapedIdent }
                    tokens.append(
                        GenericMQToken(
                            kind: .dimension,
                            flags: baseFlags,
                            utf8Start: tokStart,
                            utf8End: Int32(i),
                            identStart: unitSpan.identStart,
                            identEnd: unitSpan.identEnd,
                            numericValue: num.value
                        )
                    )
                } else if i < bytes.count && bytes[i] == 0x25 {
                    i += 1
                    tokens.append(
                        GenericMQToken(
                            kind: .percentage,
                            flags: baseFlags,
                            utf8Start: tokStart,
                            utf8End: Int32(i),
                            numericValue: num.value
                        )
                    )
                } else {
                    tokens.append(
                        GenericMQToken(
                            kind: .number,
                            flags: baseFlags,
                            utf8Start: tokStart,
                            utf8End: Int32(i),
                            numericValue: num.value
                        )
                    )
                }
                continue
            }

            if wouldStartIdentSequence(bytes, at: i) {
                let span = consumeIdentSpan(bytes, &i, escapedStrings: &escapedStrings)
                let flags: UInt8 = span.hasEscape ? GenericMQToken.flagHasEscapedIdent : 0
                if i < bytes.count && bytes[i] == 0x28 {
                    i += 1
                    let isURL: Bool
                    if span.hasEscape {
                        isURL = (asciiLowercased(escapedStrings[Int(span.identStart)]) == "url")
                    } else {
                        let s = Int(span.identStart)
                        isURL =
                            (Int(span.identEnd) - s == 3)
                            && mqLowerASCII(bytes[s]) == 0x75
                            && mqLowerASCII(bytes[s + 1]) == 0x72
                            && mqLowerASCII(bytes[s + 2]) == 0x6C
                    }
                    if isURL {
                        var probe = i
                        while probe < bytes.count && isCSSWhitespace(bytes[probe]) {
                            probe += 1
                        }
                        if probe >= bytes.count || (bytes[probe] != 0x22 && bytes[probe] != 0x27) {
                            var urlTok = consumeUnquotedUrl(bytes, &i)
                            urlTok.utf8Start = tokStart
                            urlTok.utf8End = Int32(i)
                            tokens.append(urlTok)
                            continue
                        }
                    }
                    blockStack.append(.rightParen)
                    tokens.append(
                        GenericMQToken(
                            kind: .function,
                            blockType: .blockStart,
                            flags: flags,
                            utf8Start: tokStart,
                            utf8End: Int32(i),
                            identStart: span.identStart,
                            identEnd: span.identEnd
                        )
                    )
                } else {
                    tokens.append(
                        GenericMQToken(
                            kind: .ident,
                            flags: flags,
                            utf8Start: tokStart,
                            utf8End: Int32(i),
                            identStart: span.identStart,
                            identEnd: span.identEnd
                        )
                    )
                }
                continue
            }

            if b == 0x22 || b == 0x27 {
                var strTok = consumeStringToken(bytes, &i, quote: b)
                strTok.utf8Start = tokStart
                strTok.utf8End = Int32(i)
                tokens.append(strTok)
                continue
            }

            if b == 0x23 {
                i += 1
                if i < bytes.count && (isIdentByte(bytes[i]) || isValidEscape(bytes, at: i)) {
                    let span = consumeIdentSpan(bytes, &i, escapedStrings: &escapedStrings)
                    tokens.append(
                        GenericMQToken(
                            kind: .hash,
                            flags: span.hasEscape ? GenericMQToken.flagHasEscapedIdent : 0,
                            utf8Start: tokStart,
                            utf8End: Int32(i),
                            identStart: span.identStart,
                            identEnd: span.identEnd
                        )
                    )
                } else {
                    tokens.append(
                        GenericMQToken(
                            kind: .delimiter,
                            delimiterScalar: 0x23,
                            utf8Start: tokStart,
                            utf8End: Int32(i)
                        )
                    )
                }
                continue
            }

            if b == 0x40 {
                i += 1
                if wouldStartIdentSequence(bytes, at: i) {
                    let span = consumeIdentSpan(bytes, &i, escapedStrings: &escapedStrings)
                    tokens.append(
                        GenericMQToken(
                            kind: .atKeyword,
                            flags: span.hasEscape ? GenericMQToken.flagHasEscapedIdent : 0,
                            utf8Start: tokStart,
                            utf8End: Int32(i),
                            identStart: span.identStart,
                            identEnd: span.identEnd
                        )
                    )
                } else {
                    tokens.append(
                        GenericMQToken(
                            kind: .delimiter,
                            delimiterScalar: 0x40,
                            utf8Start: tokStart,
                            utf8End: Int32(i)
                        )
                    )
                }
                continue
            }

            if b == 0x3C && i + 3 < bytes.count && bytes[i + 1] == 0x21 && bytes[i + 2] == 0x2D && bytes[i + 3] == 0x2D {
                i += 4
                tokens.append(GenericMQToken(kind: .cdo, utf8Start: tokStart, utf8End: Int32(i)))
                continue
            }
            if b == 0x2D && i + 2 < bytes.count && bytes[i + 1] == 0x2D && bytes[i + 2] == 0x3E {
                i += 3
                tokens.append(GenericMQToken(kind: .cdc, utf8Start: tokStart, utf8End: Int32(i)))
                continue
            }

            let scalar = consumeUTF8Scalar(bytes, &i)
            tokens.append(
                GenericMQToken(
                    kind: .delimiter,
                    delimiterScalar: scalar.value,
                    utf8Start: tokStart,
                    utf8End: Int32(i)
                )
            )
        }
        return (tokens, escapedStrings)
    }
}

struct GenericMQTokenCursor {
    let tokens: [GenericMQToken]
    let source: Swift.String
    let escapedStrings: [Swift.String]
    var index: Int
    let end: Int

    init(
        _ tokens: [GenericMQToken],
        start: Int = 0,
        end: Int? = nil,
        source: Swift.String = "",
        escapedStrings: [Swift.String] = []
    ) {
        self.tokens = tokens
        self.source = source
        self.escapedStrings = escapedStrings
        self.index = max(0, min(start, tokens.count))
        let resolvedEnd = end ?? tokens.count
        self.end = max(self.index, min(resolvedEnd, tokens.count))
    }

    init(source string: Swift.String) {
        let res = GenericMQTokenizer.tokenizeWithEscapes(string.utf8Span.span)
        self.init(res.tokens, source: string, escapedStrings: res.escapedStrings)
    }

    var atEnd: Bool {
        index >= end
    }

    var count: Int {
        end - index
    }

    @inline(always)
    private static func sliceUTF8String(_ bytes: Span<UInt8>, start: Int, end: Int) -> Swift.String {
        guard start < end, end <= bytes.count else { return "" }
        if let valid = try? UTF8Span(validating: bytes.extracting(start..<end)) {
            return Swift.String(copying: valid)
        }
        var buf: [UInt8] = []
        buf.reserveCapacity(end - start)
        for k in start..<end {
            buf.append(bytes[k])
        }
        return Swift.String(decoding: buf, as: Unicode.UTF8.self)
    }

    func tokenText(_ tok: GenericMQToken) -> Swift.String {
        if tok.hasEscapedIdent {
            return escapedStrings[Int(tok.identStart)]
        }
        return Self.sliceUTF8String(source.utf8Span.span, start: Int(tok.identStart), end: Int(tok.identEnd))
    }

    func tokenLowerText(_ tok: GenericMQToken) -> Swift.String {
        if tok.hasEscapedIdent {
            return GenericMQTokenizer.asciiLowercased(escapedStrings[Int(tok.identStart)])
        }
        let sourceBytes = source.utf8Span.span
        let s = Int(tok.identStart)
        let e = Int(tok.identEnd)
        guard s < e, e <= sourceBytes.count else { return "" }
        var hasUpper = false
        for k in s..<e where sourceBytes[k] >= 0x41 && sourceBytes[k] <= 0x5A {
            hasUpper = true
            break
        }
        if !hasUpper {
            return Self.sliceUTF8String(sourceBytes, start: s, end: e)
        }
        var buf: [UInt8] = []
        buf.reserveCapacity(e - s)
        for k in s..<e {
            buf.append(mqLowerASCII(sourceBytes[k]))
        }
        return Swift.String(decoding: buf, as: Unicode.UTF8.self)
    }

    @inline(always)
    func isIdentLower2(_ tok: GenericMQToken, _ b0: UInt8, _ b1: UInt8) -> Bool {
        guard tok.kind == .ident else { return false }
        if !tok.hasEscapedIdent {
            let sourceBytes = source.utf8Span.span
            let s = Int(tok.identStart)
            return Int(tok.identEnd) - s == 2
                && mqLowerASCII(sourceBytes[s]) == b0
                && mqLowerASCII(sourceBytes[s + 1]) == b1
        }
        let escaped = escapedStrings[Int(tok.identStart)]
        let esc = escaped.utf8Span.span
        return esc.count == 2 && mqLowerASCII(esc[0]) == b0 && mqLowerASCII(esc[1]) == b1
    }

    @inline(always)
    func isIdentLower3(_ tok: GenericMQToken, _ b0: UInt8, _ b1: UInt8, _ b2: UInt8) -> Bool {
        guard tok.kind == .ident else { return false }
        if !tok.hasEscapedIdent {
            let sourceBytes = source.utf8Span.span
            let s = Int(tok.identStart)
            return Int(tok.identEnd) - s == 3
                && mqLowerASCII(sourceBytes[s]) == b0
                && mqLowerASCII(sourceBytes[s + 1]) == b1
                && mqLowerASCII(sourceBytes[s + 2]) == b2
        }
        let escaped = escapedStrings[Int(tok.identStart)]
        let esc = escaped.utf8Span.span
        return esc.count == 3
            && mqLowerASCII(esc[0]) == b0
            && mqLowerASCII(esc[1]) == b1
            && mqLowerASCII(esc[2]) == b2
    }

    @inline(always)
    func isIdentLower4(_ tok: GenericMQToken, _ b0: UInt8, _ b1: UInt8, _ b2: UInt8, _ b3: UInt8) -> Bool {
        guard tok.kind == .ident else { return false }
        if !tok.hasEscapedIdent {
            let sourceBytes = source.utf8Span.span
            let s = Int(tok.identStart)
            return Int(tok.identEnd) - s == 4
                && mqLowerASCII(sourceBytes[s]) == b0
                && mqLowerASCII(sourceBytes[s + 1]) == b1
                && mqLowerASCII(sourceBytes[s + 2]) == b2
                && mqLowerASCII(sourceBytes[s + 3]) == b3
        }
        let escaped = escapedStrings[Int(tok.identStart)]
        let esc = escaped.utf8Span.span
        return esc.count == 4
            && mqLowerASCII(esc[0]) == b0
            && mqLowerASCII(esc[1]) == b1
            && mqLowerASCII(esc[2]) == b2
            && mqLowerASCII(esc[3]) == b3
    }

    func tokenLengthUnit(_ tok: GenericMQToken) -> GenericMQLengthUnit? {
        if !tok.hasEscapedIdent {
            return GenericMQLengthUnit.fromUTF8(
                source.utf8Span.span,
                start: Int(tok.identStart),
                end: Int(tok.identEnd)
            )
        }
        return GenericMQLengthUnit(unitNameLower: tokenLowerText(tok))
    }

    func tokenResolutionUnit(_ tok: GenericMQToken) -> GenericMQResolutionUnit? {
        if !tok.hasEscapedIdent {
            return GenericMQResolutionUnit.fromUTF8(
                source.utf8Span.span,
                start: Int(tok.identStart),
                end: Int(tok.identEnd)
            )
        }
        return GenericMQResolutionUnit(unitNameLower: tokenLowerText(tok))
    }

    func tokenKeywordId(_ tok: GenericMQToken) -> UInt16? {
        if !tok.hasEscapedIdent {
            return MediaQueryKeywordTable.keywordIdFromUTF8(
                source.utf8Span.span,
                start: Int(tok.identStart),
                end: Int(tok.identEnd)
            )
        }
        return MediaQueryKeywordTable.keywordId(forLower: tokenLowerText(tok))
    }

    func lookupFeatureSchema(
        _ tok: GenericMQToken,
        allowMinMaxPrefix: Bool,
        context: GenericMQParserContext
    ) -> (schema: GenericMQFeatureSchema, op: GenericMQComparisonOp)? {
        if !tok.hasEscapedIdent {
            return MediaQueryFeaturesTable.lookupUTF8(
                source.utf8Span.span,
                start: Int(tok.identStart),
                end: Int(tok.identEnd),
                allowMinMaxPrefix: allowMinMaxPrefix,
                context: context
            )
        }
        let esc = escapedStrings[Int(tok.identStart)]
        let escSpan = esc.utf8Span.span
        return MediaQueryFeaturesTable.lookupUTF8(
            escSpan,
            start: 0,
            end: escSpan.count,
            allowMinMaxPrefix: allowMinMaxPrefix,
            context: context
        )
    }

    func peek() -> GenericMQToken? {
        guard index < end else { return nil }
        return tokens[index]
    }

    mutating func consume() -> GenericMQToken? {
        guard index < end else { return nil }
        let tok = tokens[index]
        index += 1
        return tok
    }

    mutating func consumeWhitespace() {
        while index < end && tokens[index].kind == .whitespace {
            index += 1
        }
    }

    mutating func consumeIncludingWhitespace() -> GenericMQToken? {
        let tok = consume()
        consumeWhitespace()
        return tok
    }

    mutating func consumeAll() {
        index = end
    }

    func rangeUntil(_ other: GenericMQTokenCursor) -> GenericMQTokenCursor {
        GenericMQTokenCursor(
            tokens,
            start: index,
            end: min(end, other.index),
            source: source,
            escapedStrings: escapedStrings
        )
    }

    mutating func consumeBlock() -> GenericMQTokenCursor {
        guard index < end else {
            return GenericMQTokenCursor(
                tokens,
                start: end,
                end: end,
                source: source,
                escapedStrings: escapedStrings
            )
        }
        let openTok = tokens[index]
        guard openTok.blockType == .blockStart else {
            return GenericMQTokenCursor(
                tokens,
                start: index,
                end: index,
                source: source,
                escapedStrings: escapedStrings
            )
        }
        let expectedEnd: GenericMQTokenKind
        switch openTok.kind {
        case .function, .leftParen: expectedEnd = .rightParen
        case .leftBracket: expectedEnd = .rightBracket
        case .leftBrace: expectedEnd = .rightBrace
        default: expectedEnd = .rightParen
        }
        index += 1
        let contentStart = index
        var stack: [GenericMQTokenKind] = []
        stack.reserveCapacity(8)
        stack.append(expectedEnd)
        while index < end {
            let cur = tokens[index]
            if cur.blockType == .blockStart {
                switch cur.kind {
                case .function, .leftParen: stack.append(.rightParen)
                case .leftBracket: stack.append(.rightBracket)
                case .leftBrace: stack.append(.rightBrace)
                default: stack.append(.rightParen)
                }
                index += 1
            } else if cur.blockType == .blockEnd && cur.kind == stack.last {
                _ = stack.popLast()
                if stack.isEmpty {
                    let contentEnd = index
                    index += 1
                    return GenericMQTokenCursor(
                        tokens,
                        start: contentStart,
                        end: contentEnd,
                        source: source,
                        escapedStrings: escapedStrings
                    )
                }
                index += 1
            } else {
                index += 1
            }
        }
        return GenericMQTokenCursor(
            tokens,
            start: contentStart,
            end: end,
            source: source,
            escapedStrings: escapedStrings
        )
    }

    mutating func consumeComponentValue() {
        guard let tok = peek() else { return }
        if tok.blockType == .blockStart {
            _ = consumeBlock()
        } else {
            _ = consume()
        }
    }

    mutating func consumeAnyValue() -> Bool {
        var cursor = index
        while cursor < end {
            let tok = tokens[cursor]
            if tok.kind == .badString || tok.kind == .badUrl {
                return false
            }
            if tok.blockType == .notBlock
                && (tok.kind == .rightParen || tok.kind == .rightBracket || tok.kind == .rightBrace)
            {
                return false
            }
            cursor += 1
        }
        index = end
        return true
    }

    func serializeCustomProperty() -> Swift.String {
        let sourceBytes = source.utf8Span.span
        guard index < end, !sourceBytes.isEmpty else { return "" }
        let startOffset = Int(tokens[index].utf8Start)
        let lastToken = tokens[end - 1]
        var endOffset = Int(lastToken.utf8End)
        if lastToken.kind == .delimiter && lastToken.delimiterScalar == 0x5C {
            guard endOffset < sourceBytes.count && sourceBytes[endOffset] == 0x0A else {
                return Self.sliceUTF8String(sourceBytes, start: startOffset, end: endOffset) + "\n"
            }
            endOffset += 1
        }
        return Self.sliceUTF8String(sourceBytes, start: startOffset, end: endOffset)
    }
}

enum GenericMQMathParser {
    static func parseMathFunction(
        nameLower: Swift.String,
        block: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> (expr: GenericMQCalcExpr, category: GenericMQCalcCategory)? {
        guard let parsed = parseMathFunctionUnresolved(nameLower: nameLower, block: &block, context: context) else {
            return nil
        }
        return (simplifyCalc(parsed.expr), parsed.category)
    }

    private static func parseMathFunctionUnresolved(
        nameLower: Swift.String,
        block: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> (expr: GenericMQCalcExpr, category: GenericMQCalcCategory)? {
        block.consumeWhitespace()
        switch nameLower {
        case "calc", "-webkit-calc":
            guard let res = parseCalcSum(&block, context: context) else { return nil }
            block.consumeWhitespace()
            guard block.atEnd else { return nil }
            return res

        case "min", "max":
            var args: [GenericMQCalcExpr] = []
            args.reserveCapacity(4)
            var commonCat: GenericMQCalcCategory?
            while true {
                block.consumeWhitespace()
                guard let item = parseCalcSum(&block, context: context) else { return nil }
                if let existing = commonCat {
                    guard let merged = unifyAdditiveCategories(existing, item.category) else { return nil }
                    commonCat = merged
                } else {
                    commonCat = item.category
                }
                args.append(item.expr)
                block.consumeWhitespace()
                if block.atEnd { break }
                guard let tok = block.peek(), tok.kind == .comma else { return nil }
                _ = block.consumeIncludingWhitespace()
            }
            guard let finalCat = commonCat, !args.isEmpty else { return nil }
            let promoted = (finalCat == .integer) ? GenericMQCalcCategory.number : finalCat
            if nameLower == "min" {
                return (.min(args, promoted), promoted)
            }
            return (.max(args, promoted), promoted)

        case "clamp":
            block.consumeWhitespace()
            let minPart: (expr: GenericMQCalcExpr?, cat: GenericMQCalcCategory?)
            if let tok = block.peek(), block.isIdentLower4(tok, 0x6E, 0x6F, 0x6E, 0x65) {
                _ = block.consumeIncludingWhitespace()
                minPart = (nil, nil)
            } else {
                guard let parsedMin = parseCalcSum(&block, context: context) else { return nil }
                minPart = (parsedMin.expr, parsedMin.category)
            }
            block.consumeWhitespace()
            guard let comma1 = block.peek(), comma1.kind == .comma else { return nil }
            _ = block.consumeIncludingWhitespace()

            guard let valPart = parseCalcSum(&block, context: context) else { return nil }
            var unified = valPart.category
            if let minCat = minPart.cat {
                guard let m = unifyAdditiveCategories(unified, minCat) else { return nil }
                unified = m
            }
            block.consumeWhitespace()
            guard let comma2 = block.peek(), comma2.kind == .comma else { return nil }
            _ = block.consumeIncludingWhitespace()

            let maxPart: (expr: GenericMQCalcExpr?, cat: GenericMQCalcCategory?)
            if let tok = block.peek(), block.isIdentLower4(tok, 0x6E, 0x6F, 0x6E, 0x65) {
                _ = block.consumeIncludingWhitespace()
                maxPart = (nil, nil)
            } else {
                guard let parsedMax = parseCalcSum(&block, context: context) else { return nil }
                maxPart = (parsedMax.expr, parsedMax.category)
            }
            block.consumeWhitespace()
            guard block.atEnd else { return nil }
            if let maxCat = maxPart.cat {
                guard let m = unifyAdditiveCategories(unified, maxCat) else { return nil }
                unified = m
            }
            let promoted = (unified == .integer) ? GenericMQCalcCategory.number : unified
            return (.clamp(min: minPart.expr, val: valPart.expr, max: maxPart.expr, promoted), promoted)

        case "abs":
            guard let inner = parseCalcSum(&block, context: context) else { return nil }
            block.consumeWhitespace()
            guard block.atEnd else { return nil }
            let promoted = (inner.category == .integer) ? GenericMQCalcCategory.number : inner.category
            return (.abs(inner.expr, promoted), promoted)

        case "sign":
            guard let inner = parseCalcSum(&block, context: context) else { return nil }
            block.consumeWhitespace()
            guard block.atEnd else { return nil }
            return (.sign(inner.expr), .number)

        case "env":
            guard let nameTok = block.peek(), nameTok.kind == .ident else { return nil }
            let varName = block.tokenText(nameTok)
            _ = block.consume()
            while !block.atEnd {
                block.consumeWhitespace()
                guard let next = block.peek(), next.kind == .number && next.isInteger && next.numericValue >= 0 else {
                    break
                }
                _ = block.consume()
            }
            block.consumeWhitespace()
            if block.atEnd {
                return envDefaultCategory(name: varName, fallback: nil)
            }
            guard let comma = block.peek(), comma.kind == .comma else { return nil }
            _ = block.consumeIncludingWhitespace()
            guard let fb = parseCalcSum(&block, context: context) else { return nil }
            block.consumeWhitespace()
            guard block.atEnd else { return nil }
            return (.env(name: varName, fallback: fb.expr), fb.category)

        default:
            return nil
        }
    }

    private static func envDefaultCategory(
        name: Swift.String,
        fallback: GenericMQCalcExpr?
    ) -> (expr: GenericMQCalcExpr, category: GenericMQCalcCategory)? {
        switch name {
        case "safe-area-inset-top", "safe-area-inset-right", "safe-area-inset-bottom", "safe-area-inset-left",
            "safe-area-max-inset-top", "safe-area-max-inset-right", "safe-area-max-inset-bottom",
            "safe-area-max-inset-left", "viewport-segment-width", "viewport-segment-height",
            "viewport-segment-top", "viewport-segment-left", "viewport-segment-bottom", "viewport-segment-right",
            "titlebar-area-x", "titlebar-area-y", "titlebar-area-width", "titlebar-area-height",
            "keyboard-inset-top", "keyboard-inset-right", "keyboard-inset-bottom", "keyboard-inset-left",
            "keyboard-inset-width", "keyboard-inset-height":
            return (.env(name: name, fallback: fallback), .length)
        case "preferred-text-scale":
            return (.env(name: name, fallback: fallback), .number)
        default:
            return nil
        }
    }

    private static func numericUnitIdentity(_ expr: GenericMQCalcExpr) -> Swift.String? {
        switch expr {
        case .number: return "#"
        case .percentage: return "%"
        case .length(_, let u): return u.cssUnitText
        case .resolution(_, let u): return u.cssUnitText
        default: return nil
        }
    }

    private static func numericSortKey(_ expr: GenericMQCalcExpr) -> (Int, Swift.String) {
        switch expr {
        case .number: return (0, "")
        case .percentage: return (1, "")
        case .length(_, let u): return (2, u.cssUnitText)
        case .resolution(_, let u): return (2, u.cssUnitText)
        default: return (3, "")
        }
    }

    private static func scaleNumericLeaf(_ expr: GenericMQCalcExpr, by factor: Double, factorIsInt: Bool) -> GenericMQCalcExpr? {
        switch expr {
        case .number(let v, let isInt): return .number(v * factor, isInteger: isInt && factorIsInt)
        case .percentage(let v): return .percentage(v * factor)
        case .length(let v, let u): return .length(v * factor, u)
        case .resolution(let v, let u): return .resolution(v * factor, u)
        default: return nil
        }
    }

    private static func addMatchingNumericLeaf(_ lhs: GenericMQCalcExpr, _ rhs: GenericMQCalcExpr) -> GenericMQCalcExpr? {
        switch (lhs, rhs) {
        case (.number(let a, let ia), .number(let b, let ib)):
            return .number(a + b, isInteger: ia && ib)
        case (.percentage(let a), .percentage(let b)):
            return .percentage(a + b)
        case (.length(let a, let ua), .length(let b, let ub)) where ua == ub:
            return .length(a + b, ua)
        case (.resolution(let a, let ua), .resolution(let b, let ub)) where ua == ub:
            return .resolution(a + b, ua)
        default:
            return nil
        }
    }

    @inline(always)
    private static func mqMinWithSignedZero(_ a: Double, _ b: Double) -> Double {
        if a == b {
            return a.sign == .minus ? a : b
        }
        return b < a ? b : a
    }

    @inline(always)
    private static func mqMaxWithSignedZero(_ a: Double, _ b: Double) -> Double {
        if a == b {
            return a.sign == .minus ? b : a
        }
        return a < b ? b : a
    }

    @inline(always)
    private static func mqCalcMin(_ a: Double, _ b: Double) -> Double {
        if a.isNaN {
            return a
        }
        if b.isNaN {
            return b
        }
        return mqMinWithSignedZero(a, b)
    }

    @inline(always)
    private static func mqCalcMax(_ a: Double, _ b: Double) -> Double {
        if a.isNaN {
            return a
        }
        if b.isNaN {
            return b
        }
        return mqMaxWithSignedZero(a, b)
    }

    private static func numericScalar(_ expr: GenericMQCalcExpr) -> Double? {
        switch expr {
        case .number(let v, _),
            .percentage(let v),
            .length(let v, _),
            .resolution(let v, _):
            return v
        default:
            return nil
        }
    }

    private static func withNumericScalar(_ expr: GenericMQCalcExpr, _ newValue: Double) -> GenericMQCalcExpr {
        switch expr {
        case .number(_, let isInt): return .number(newValue, isInteger: isInt)
        case .percentage: return .percentage(newValue)
        case .length(_, let u): return .length(newValue, u)
        case .resolution(_, let u): return .resolution(newValue, u)
        default: return expr
        }
    }

    private static func mergeExtremaLeaf(_ lhs: GenericMQCalcExpr, _ rhs: GenericMQCalcExpr, isMin: Bool) -> GenericMQCalcExpr? {
        guard let idA = numericUnitIdentity(lhs), let idB = numericUnitIdentity(rhs), idA == idB,
            let va = numericScalar(lhs), let vb = numericScalar(rhs)
        else {
            return nil
        }
        let combined = isMin ? mqCalcMin(va, vb) : mqCalcMax(va, vb)
        if case .number(_, let ia) = lhs, case .number(_, let ib) = rhs {
            return .number(combined, isInteger: ia && ib)
        }
        return withNumericScalar(lhs, combined)
    }

    static func simplifyCalc(_ expr: GenericMQCalcExpr) -> GenericMQCalcExpr {
        switch expr {
        case .number, .percentage:
            return expr
        case .length(let v, let u):
            if let f = u.canonicalPixelsFactor {
                return .length(v * f, .px)
            }
            return expr
        case .resolution(let v, let u):
            return .resolution(v * u.dppxFactor, .dppx)
        case .env(let name, let fb):
            return .env(name: name, fallback: fb.map(simplifyCalc))
        case .negate(let sub):
            let s = simplifyCalc(sub)
            if let negated = scaleNumericLeaf(s, by: -1.0, factorIsInt: true) {
                return negated
            }
            if case .negate(let inner) = s {
                return inner
            }
            if case .sum(let items) = s {
                var out: [GenericMQCalcExpr] = []
                out.reserveCapacity(items.count)
                var allNumeric = true
                for item in items {
                    guard let neg = scaleNumericLeaf(item, by: -1.0, factorIsInt: true) else {
                        allNumeric = false
                        break
                    }
                    out.append(neg)
                }
                if allNumeric {
                    return .sum(out)
                }
            }
            return .negate(s)
        case .invert(let sub):
            let s = simplifyCalc(sub)
            if case .number(let v, _) = s {
                return .number(1.0 / v, isInteger: false)
            }
            if case .invert(let inner) = s {
                return inner
            }
            return .invert(s)
        case .product(let rawItems):
            var flat: [GenericMQCalcExpr] = []
            flat.reserveCapacity(rawItems.count)
            for raw in rawItems {
                let s = simplifyCalc(raw)
                if case .product(let subItems) = s {
                    flat.append(contentsOf: subItems)
                } else {
                    flat.append(s)
                }
            }
            var numProd = 1.0
            var numAllInt = true
            var numCount = 0
            var rest: [GenericMQCalcExpr] = []
            rest.reserveCapacity(flat.count)
            for item in flat {
                if case .number(let v, let isInt) = item {
                    numProd *= v
                    numAllInt = numAllInt && isInt
                    numCount += 1
                } else {
                    rest.append(item)
                }
            }
            if rest.isEmpty {
                return .number(numProd, isInteger: numAllInt)
            }
            if rest.count == 1 {
                if let scaled = scaleNumericLeaf(rest[0], by: numProd, factorIsInt: numAllInt) {
                    return scaled
                }
                if case .sum(let sumItems) = rest[0] {
                    var scaledSum: [GenericMQCalcExpr] = []
                    scaledSum.reserveCapacity(sumItems.count)
                    var allNumeric = true
                    for term in sumItems {
                        guard let sc = scaleNumericLeaf(term, by: numProd, factorIsInt: numAllInt) else {
                            allNumeric = false
                            break
                        }
                        scaledSum.append(sc)
                    }
                    if allNumeric {
                        return .sum(scaledSum)
                    }
                }
                if numCount == 0 || numProd == 1.0 {
                    return rest[0]
                }
            }
            if numCount > 0 && numProd != 1.0 {
                rest.insert(.number(numProd, isInteger: numAllInt), at: 0)
            }
            return rest.count == 1 ? rest[0] : .product(rest)
        case .sum(let rawItems):
            var flat: [GenericMQCalcExpr] = []
            flat.reserveCapacity(rawItems.count)
            for raw in rawItems {
                let s = simplifyCalc(raw)
                if case .sum(let subItems) = s {
                    flat.append(contentsOf: subItems)
                } else {
                    flat.append(s)
                }
            }
            var merged: [GenericMQCalcExpr] = []
            merged.reserveCapacity(flat.count)
            for item in flat {
                if let id = numericUnitIdentity(item),
                    let existingIdx = merged.firstIndex(where: { numericUnitIdentity($0) == id }),
                    let combined = addMatchingNumericLeaf(merged[existingIdx], item)
                {
                    merged[existingIdx] = combined
                } else {
                    merged.append(item)
                }
            }
            if merged.count == 1 {
                return merged[0]
            }
            let indexed = merged.enumerated()
                .sorted { lhs, rhs in
                    let ka = numericSortKey(lhs.element)
                    let kb = numericSortKey(rhs.element)
                    if ka != kb { return ka < kb }
                    return lhs.offset < rhs.offset
                }
            return .sum(indexed.map(\.element))
        case .abs(let sub, let cat):
            let s = simplifyCalc(sub)
            if let v = numericScalar(s) {
                return withNumericScalar(s, Swift.abs(v))
            }
            return .abs(s, cat)
        case .sign(let sub):
            let s = simplifyCalc(sub)
            if let v = numericScalar(s) {
                let sv = v.isNaN ? Double.nan : (v > 0 ? 1.0 : (v < 0 ? -1.0 : v))
                return .number(sv, isInteger: false)
            }
            return .sign(s)
        case .min(let args, let cat), .max(let args, let cat):
            let isMin: Bool
            if case .min = expr {
                isMin = true
            } else {
                isMin = false
            }
            let simplifiedArgs = args.map(simplifyCalc)
            if simplifiedArgs.count == 1 {
                return simplifiedArgs[0]
            }
            var merged: [GenericMQCalcExpr] = []
            merged.reserveCapacity(simplifiedArgs.count)
            for arg in simplifiedArgs {
                if let id = numericUnitIdentity(arg),
                    let idx = merged.firstIndex(where: { numericUnitIdentity($0) == id }),
                    let combined = mergeExtremaLeaf(merged[idx], arg, isMin: isMin)
                {
                    merged[idx] = combined
                } else {
                    merged.append(arg)
                }
            }
            if merged.count == 1 {
                return merged[0]
            }
            return isMin ? .min(merged, cat) : .max(merged, cat)
        case .clamp(let lo, let val, let hi, let cat):
            let sLo = lo.map(simplifyCalc)
            let sVal = simplifyCalc(val)
            let sHi = hi.map(simplifyCalc)
            if sLo == nil && sHi == nil {
                return sVal
            }
            if sLo == nil, let sHi {
                if let vVal = numericScalar(sVal), let valId = numericUnitIdentity(sVal),
                    let vHi = numericScalar(sHi), numericUnitIdentity(sHi) == valId
                {
                    return withNumericScalar(sVal, mqCalcMin(vVal, vHi))
                }
                return .min([sVal, sHi], cat)
            }
            if let sLo, sHi == nil {
                if let vVal = numericScalar(sVal), let valId = numericUnitIdentity(sVal),
                    let vLo = numericScalar(sLo), numericUnitIdentity(sLo) == valId
                {
                    return withNumericScalar(sVal, mqCalcMax(vLo, vVal))
                }
                return .max([sLo, sVal], cat)
            }
            if let sLo, let sHi,
                let vVal = numericScalar(sVal), let valId = numericUnitIdentity(sVal),
                let vLo = numericScalar(sLo), numericUnitIdentity(sLo) == valId,
                let vHi = numericScalar(sHi), numericUnitIdentity(sHi) == valId
            {
                let clamped =
                    (vLo.isNaN || vVal.isNaN || vHi.isNaN)
                    ? .nan
                    : mqMaxWithSignedZero(vLo, mqMinWithSignedZero(vVal, vHi))
                return withNumericScalar(sVal, clamped)
            }
            return .clamp(min: sLo, val: sVal, max: sHi, cat)
        }
    }

    static func unifyAdditiveCategories(
        _ lhs: GenericMQCalcCategory,
        _ rhs: GenericMQCalcCategory
    ) -> GenericMQCalcCategory? {
        if lhs == rhs {
            return lhs
        }
        if (lhs == .integer && rhs == .number) || (lhs == .number && rhs == .integer) {
            return .number
        }
        return nil
    }

    static func parseCalcSum(
        _ cursor: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> (expr: GenericMQCalcExpr, category: GenericMQCalcCategory)? {
        guard let first = parseCalcProduct(&cursor, context: context) else { return nil }
        var terms: [GenericMQCalcExpr] = []
        terms.reserveCapacity(4)
        terms.append(first.expr)
        var cat = first.category

        while !cursor.atEnd {
            let saved = cursor
            let hadLeadingWS = (cursor.peek()?.kind == .whitespace)
            cursor.consumeWhitespace()
            guard let opTok = cursor.peek(), opTok.kind == .delimiter,
                opTok.delimiterScalar == 0x2B || opTok.delimiterScalar == 0x2D
            else {
                cursor = saved
                break
            }
            guard hadLeadingWS else {
                return nil
            }
            let isMinus = (opTok.delimiterScalar == 0x2D)
            _ = cursor.consume()
            guard cursor.peek()?.kind == .whitespace else {
                return nil
            }
            cursor.consumeWhitespace()
            guard let rhs = parseCalcProduct(&cursor, context: context) else {
                return nil
            }
            guard let merged = unifyAdditiveCategories(cat, rhs.category) else {
                return nil
            }
            cat = merged
            terms.append(isMinus ? .negate(rhs.expr) : rhs.expr)
        }
        if terms.count == 1 {
            return (terms[0], cat)
        }
        return (.sum(terms), cat)
    }

    static func parseCalcProduct(
        _ cursor: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> (expr: GenericMQCalcExpr, category: GenericMQCalcCategory)? {
        guard let first = parseCalcValue(&cursor, context: context) else { return nil }
        var factors: [GenericMQCalcExpr] = []
        factors.reserveCapacity(4)
        factors.append(first.expr)
        var cat = first.category

        while !cursor.atEnd {
            let saved = cursor
            cursor.consumeWhitespace()
            guard let opTok = cursor.peek(), opTok.kind == .delimiter,
                opTok.delimiterScalar == 0x2A || opTok.delimiterScalar == 0x2F
            else {
                cursor = saved
                break
            }
            let isDivide = (opTok.delimiterScalar == 0x2F)
            _ = cursor.consumeIncludingWhitespace()
            guard let rhs = parseCalcValue(&cursor, context: context) else {
                return nil
            }
            if isDivide {
                guard rhs.category == .integer || rhs.category == .number else {
                    return nil
                }
                if cat == .integer {
                    cat = .number
                }
                factors.append(.invert(rhs.expr))
            } else {
                if cat == .integer && rhs.category == .integer {
                    cat = .integer
                } else if cat == .integer || cat == .number {
                    cat = (rhs.category == .integer) ? .number : rhs.category
                } else if rhs.category == .integer || rhs.category == .number {
                    // Keep `cat` (e.g. `.length`, `.resolution`).
                } else {
                    return nil
                }
                factors.append(rhs.expr)
            }
        }
        if factors.count == 1 {
            return (factors[0], cat)
        }
        return (.product(factors), cat)
    }

    static func parseCalcValue(
        _ cursor: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> (expr: GenericMQCalcExpr, category: GenericMQCalcCategory)? {
        cursor.consumeWhitespace()
        guard let tok = cursor.peek() else { return nil }

        switch tok.kind {
        case .number:
            _ = cursor.consume()
            return (.number(tok.numericValue, isInteger: tok.isInteger), tok.isInteger ? .integer : .number)

        case .dimension:
            if let lenUnit = cursor.tokenLengthUnit(tok) {
                _ = cursor.consume()
                return (.length(tok.numericValue, lenUnit), .length)
            }
            if let resUnit = cursor.tokenResolutionUnit(tok) {
                _ = cursor.consume()
                return (.resolution(tok.numericValue, resUnit), .resolution)
            }
            return nil

        case .percentage:
            _ = cursor.consume()
            return (.percentage(tok.numericValue), .percentage)

        case .ident:
            let kw = cursor.tokenLowerText(tok)
            switch kw {
            case "e":
                _ = cursor.consume()
                return (.number(2.71828182845904523536, isInteger: false), .number)
            case "pi":
                _ = cursor.consume()
                return (.number(Double.pi, isInteger: false), .number)
            case "infinity":
                _ = cursor.consume()
                return (.number(Double.infinity, isInteger: false), .number)
            case "-infinity":
                _ = cursor.consume()
                return (.number(-Double.infinity, isInteger: false), .number)
            case "nan":
                _ = cursor.consume()
                return (.number(Double.nan, isInteger: false), .number)
            default:
                return nil
            }

        case .leftParen:
            var inner = cursor.consumeBlock()
            inner.consumeWhitespace()
            guard let res = parseCalcSum(&inner, context: context) else { return nil }
            inner.consumeWhitespace()
            guard inner.atEnd else { return nil }
            return res

        case .function:
            let fnLower = cursor.tokenLowerText(tok)
            var inner = cursor.consumeBlock()
            return parseMathFunction(nameLower: fnLower, block: &inner, context: context)

        default:
            return nil
        }
    }

    static func evaluateStaticNumeric(_ expr: GenericMQCalcExpr) -> Double {
        switch expr {
        case .number(let v, _):
            return v
        case .length(let v, let unit):
            return v * (unit.canonicalPixelsFactor ?? 1.0)
        case .resolution(let v, let unit):
            return v * unit.dppxFactor
        case .percentage(let v):
            return v
        case .env(_, let fb):
            return fb.map(evaluateStaticNumeric) ?? 0.0
        case .negate(let sub):
            return -evaluateStaticNumeric(sub)
        case .sum(let items):
            var acc = 0.0
            for item in items {
                acc += evaluateStaticNumeric(item)
            }
            return acc
        case .product(let items):
            var acc = 1.0
            for item in items {
                acc *= evaluateStaticNumeric(item)
            }
            return acc
        case .invert(let sub):
            return 1.0 / evaluateStaticNumeric(sub)
        case .min(let items, _):
            guard var best = items.first.map(evaluateStaticNumeric) else { return .nan }
            for item in items.dropFirst() {
                let v = evaluateStaticNumeric(item)
                if v.isNaN { return .nan }
                if v < best { best = v }
            }
            return best
        case .max(let items, _):
            guard var best = items.first.map(evaluateStaticNumeric) else { return .nan }
            for item in items.dropFirst() {
                let v = evaluateStaticNumeric(item)
                if v.isNaN { return .nan }
                if v > best { best = v }
            }
            return best
        case .clamp(let minExpr, let valExpr, let maxExpr, _):
            var v = evaluateStaticNumeric(valExpr)
            if v.isNaN { return .nan }
            let lo = minExpr.map(evaluateStaticNumeric)
            let hi = maxExpr.map(evaluateStaticNumeric)
            if let hiVal = hi {
                if hiVal.isNaN { return .nan }
                if v > hiVal { v = hiVal }
            }
            if let loVal = lo {
                if loVal.isNaN { return .nan }
                if v < loVal { v = loVal }
            }
            return v
        case .abs(let sub, _):
            return Swift.abs(evaluateStaticNumeric(sub))
        case .sign(let sub):
            let v = evaluateStaticNumeric(sub)
            if v.isNaN || v == 0.0 { return v }
            return v > 0 ? 1.0 : -1.0
        }
    }
}

enum GenericMQSchemaType: UInt8, Equatable {
    case discrete = 0
    case range = 1
}

enum GenericMQSchemaValueType: UInt8, Equatable {
    case integer = 0
    case number = 1
    case length = 2
    case ratio = 3
    case resolution = 4
    case identifier = 5
    case customProperty = 6
}

struct GenericMQFeatureSchema: BitwiseCopyable {
    let featureId: GenericMQFeatureId
    let type: GenericMQSchemaType
    let valueType: GenericMQSchemaValueType
    let dependencies: GenericMQDynamicDeps
    var k0: UInt16 = 0
    var k1: UInt16 = 0
    var k2: UInt16 = 0
    var k3: UInt16 = 0
    var k4: UInt16 = 0

    @inline(always)
    func allowsKeyword(_ id: UInt16) -> Bool {
        id != 0 && (id == k0 || id == k1 || id == k2 || id == k3 || id == k4)
    }
}

enum GenericMQFeatureParser {
    private static func consumeNonNegativeNumberOrCalc(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> GenericMQNumericAtom? {
        guard let tok = range.peek() else { return nil }
        if tok.kind == .number {
            guard tok.numericValue >= 0 else { return nil }
            _ = range.consumeIncludingWhitespace()
            return .raw(tok.numericValue)
        }
        if tok.kind == .function {
            let saved = range
            let fnLower = range.tokenLowerText(tok)
            var block = range.consumeBlock()
            range.consumeWhitespace()
            if let parsed = GenericMQMathParser.parseMathFunction(nameLower: fnLower, block: &block, context: context),
                parsed.category == .integer || parsed.category == .number
            {
                return .calc(parsed.expr)
            }
            range = saved
        }
        return nil
    }

    static func consumeValue(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> GenericMQValue? {
        range.consumeWhitespace()
        guard let tok = range.peek() else { return nil }

        if tok.kind == .ident {
            if let kwId = range.tokenKeywordId(tok) {
                _ = range.consumeIncludingWhitespace()
                return .keyword(valueId: kwId)
            }
            return nil
        }

        do {
            var ratioProbe = range
            if let num = consumeNonNegativeNumberOrCalc(&ratioProbe, context: context),
                let slash = ratioProbe.peek(), slash.kind == .delimiter && slash.delimiterScalar == 0x2F
            {
                _ = ratioProbe.consumeIncludingWhitespace()
                if let den = consumeNonNegativeNumberOrCalc(&ratioProbe, context: context) {
                    range = ratioProbe
                    return .ratio(numerator: num, denominator: den)
                }
            }
        }

        if tok.kind == .number {
            _ = range.consumeIncludingWhitespace()
            if tok.isInteger {
                return .integer(.raw(tok.numericValue))
            }
            return .number(.raw(tok.numericValue))
        }

        if tok.kind == .dimension {
            if let lenUnit = range.tokenLengthUnit(tok) {
                _ = range.consumeIncludingWhitespace()
                return .length(tok.numericValue, lenUnit)
            }
            if let resUnit = range.tokenResolutionUnit(tok) {
                guard tok.numericValue >= 0 else { return nil }
                _ = range.consumeIncludingWhitespace()
                return .resolution(tok.numericValue, resUnit)
            }
            return nil
        }

        if tok.kind == .function {
            let saved = range
            let fnLower = range.tokenLowerText(tok)
            var block = range.consumeBlock()
            range.consumeWhitespace()
            guard let parsed = GenericMQMathParser.parseMathFunction(nameLower: fnLower, block: &block, context: context) else {
                range = saved
                return nil
            }
            switch parsed.category {
            case .integer:
                return .integer(.calc(parsed.expr))
            case .number:
                return .number(.calc(parsed.expr))
            case .length:
                return .lengthCalc(parsed.expr)
            case .resolution:
                return .resolutionCalc(parsed.expr)
            case .percentage, .angle, .time:
                range = saved
                return nil
            }
        }

        return nil
    }

    static func consumeRangeComparisonOperator(_ range: inout GenericMQTokenCursor) -> GenericMQComparisonOp? {
        guard let opToken = range.consume() else { return nil }
        guard !range.atEnd, opToken.kind == .delimiter else { return nil }

        switch opToken.delimiterScalar {
        case 0x3D:
            range.consumeWhitespace()
            return .equal
        case 0x3C:
            if let next = range.peek(), next.kind == .delimiter && next.delimiterScalar == 0x3D {
                _ = range.consumeIncludingWhitespace()
                return .lessThanOrEqual
            }
            range.consumeWhitespace()
            return .lessThan
        case 0x3E:
            if let next = range.peek(), next.kind == .delimiter && next.delimiterScalar == 0x3D {
                _ = range.consumeIncludingWhitespace()
                return .greaterThanOrEqual
            }
            range.consumeWhitespace()
            return .greaterThan
        default:
            return nil
        }
    }

    static func consumeAndValidateBooleanOrPlainFeature(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> GenericMQFeature? {
        guard let nameTok = range.peek(), nameTok.kind == .ident else {
            return nil
        }
        guard
            let resolved = range.lookupFeatureSchema(
                nameTok,
                allowMinMaxPrefix: true,
                context: context
            )
        else {
            return nil
        }
        _ = range.consumeIncludingWhitespace()

        if range.atEnd {
            guard resolved.op == .equal else { return nil }
            return GenericMQFeature(featureId: resolved.schema.featureId, syntax: .boolean)
        }

        guard let colon = range.peek(), colon.kind == .colon else {
            return nil
        }
        _ = range.consumeIncludingWhitespace()

        guard var value = consumeValue(&range, context: context), range.atEnd else {
            return nil
        }
        if resolved.schema.type == .discrete && resolved.op != .equal {
            return nil
        }
        guard validateValueAgainstSchema(&value, schema: resolved.schema) else {
            return nil
        }
        return GenericMQFeature(
            featureId: resolved.schema.featureId,
            syntax: .plain,
            rightComparison: GenericMQComparison(op: resolved.op, value: value)
        )
    }

    static func consumeAndValidateRangeFeature(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> GenericMQFeature? {
        var didFailParsing = false

        var leftComparison: GenericMQComparison?
        if range.peek()?.kind == .ident {
            leftComparison = nil
        } else if let val = consumeValue(&range, context: context) {
            if let op = consumeRangeComparisonOperator(&range) {
                leftComparison = GenericMQComparison(op: op, value: val)
            } else {
                didFailParsing = true
                leftComparison = nil
            }
        } else {
            leftComparison = nil
        }

        guard let nameTok = range.peek(), nameTok.kind == .ident,
            let resolved = range.lookupFeatureSchema(
                nameTok,
                allowMinMaxPrefix: false,
                context: context
            ),
            resolved.schema.type == .range
        else {
            return nil
        }
        _ = range.consumeIncludingWhitespace()

        var rightComparison: GenericMQComparison?
        if let op = consumeRangeComparisonOperator(&range) {
            if let val = consumeValue(&range, context: context) {
                rightComparison = GenericMQComparison(op: op, value: val)
            } else {
                didFailParsing = true
                rightComparison = nil
            }
        } else {
            rightComparison = nil
        }

        if didFailParsing || !range.atEnd {
            return nil
        }
        if leftComparison == nil && rightComparison == nil {
            return nil
        }
        if let left = leftComparison, let right = rightComparison {
            guard GenericMQComparisonOp.isConsistentThreeWay(left.op, right.op) else {
                return nil
            }
        }
        if var left = leftComparison {
            guard validateValueAgainstSchema(&left.value, schema: resolved.schema) else {
                return nil
            }
            leftComparison = left
        }
        if var right = rightComparison {
            guard validateValueAgainstSchema(&right.value, schema: resolved.schema) else {
                return nil
            }
            rightComparison = right
        }

        return GenericMQFeature(
            featureId: resolved.schema.featureId,
            syntax: .range,
            leftComparison: leftComparison,
            rightComparison: rightComparison
        )
    }

    static func consumeAndValidateFeature(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> GenericMQFeature? {
        let saved = range
        if let plainOrBool = consumeAndValidateBooleanOrPlainFeature(&range, context: context) {
            return plainOrBool
        }
        range = saved
        return consumeAndValidateRangeFeature(&range, context: context)
    }

    static func validateValueAgainstSchema(
        _ value: inout GenericMQValue,
        schema: GenericMQFeatureSchema
    ) -> Bool {
        switch schema.valueType {
        case .integer:
            if case .integer = value { return true }
            return false

        case .number:
            switch value {
            case .integer, .number: return true
            default: return false
            }

        case .length:
            switch value {
            case .length, .lengthCalc:
                return true
            case .integer(let atom):
                switch atom {
                case .raw(let rawVal):
                    return rawVal == 0.0
                case .calc:
                    return true
                }
            default:
                return false
            }

        case .resolution:
            switch value {
            case .resolution, .resolutionCalc: return true
            default: return false
            }

        case .identifier:
            if case .keyword(let valueId) = value {
                return schema.allowsKeyword(valueId)
            }
            return false

        case .ratio:
            switch value {
            case .ratio:
                return true
            case .integer(let atom), .number(let atom):
                let resolved: Double
                switch atom {
                case .raw(let v):
                    if v < 0 { return false }
                    resolved = v
                case .calc(let expr):
                    resolved = max(GenericMQMathParser.evaluateStaticNumeric(expr), 0.0)
                    if resolved.isNaN || resolved < 0 { return false }
                }
                value = .ratio(numerator: .raw(resolved), denominator: .raw(1.0))
                return true
            default:
                return false
            }

        case .customProperty:
            return false
        }
    }
}

enum MediaQueryKeywordTable {
    @inline(always)
    private static func eqLower4(
        _ bytes: Span<UInt8>,
        _ s: Int,
        _ b0: UInt8,
        _ b1: UInt8,
        _ b2: UInt8,
        _ b3: UInt8
    ) -> Bool {
        mqLowerASCII(bytes[s]) == b0
            && mqLowerASCII(bytes[s + 1]) == b1
            && mqLowerASCII(bytes[s + 2]) == b2
            && mqLowerASCII(bytes[s + 3]) == b3
    }

    static func keywordIdFromUTF8(_ bytes: Span<UInt8>, start: Int, end: Int) -> UInt16? {
        let len = end - start
        guard len >= 1, len <= 18 else { return nil }
        switch len {
        case 1:
            let b0 = mqLowerASCII(bytes[start])
            if b0 == 0x78 { return 0xFF09 }
            if b0 == 0x79 { return 0xFF0A }
            return nil
        case 2:
            let b0 = mqLowerASCII(bytes[start])
            let b1 = mqLowerASCII(bytes[start + 1])
            if b0 == 0x70 && b1 == 0x33 { return WebCore.CSSValueID.P3.rawValue }
            if b0 == 0x6F && b1 == 0x72 { return WebCore.CSSValueID.Or.rawValue }
            return nil
        case 4:
            if eqLower4(bytes, start, 0x64, 0x61, 0x72, 0x6B) { return WebCore.CSSValueID.Dark.rawValue }
            if eqLower4(bytes, start, 0x66, 0x69, 0x6E, 0x65) { return WebCore.CSSValueID.Fine.rawValue }
            if eqLower4(bytes, start, 0x6E, 0x6F, 0x6E, 0x65) { return WebCore.CSSValueID.None.rawValue }
            if eqLower4(bytes, start, 0x66, 0x61, 0x73, 0x74) { return WebCore.CSSValueID.Fast.rawValue }
            if eqLower4(bytes, start, 0x73, 0x6C, 0x6F, 0x77) { return WebCore.CSSValueID.Slow.rawValue }
            if eqLower4(bytes, start, 0x6D, 0x6F, 0x72, 0x65) { return WebCore.CSSValueID.More.rawValue }
            if eqLower4(bytes, start, 0x6C, 0x65, 0x73, 0x73) { return WebCore.CSSValueID.Less.rawValue }
            if eqLower4(bytes, start, 0x73, 0x72, 0x67, 0x62) { return WebCore.CSSValueID.SRGB.rawValue }
            if eqLower4(bytes, start, 0x68, 0x69, 0x67, 0x68) { return WebCore.CSSValueID.High.rawValue }
            if eqLower4(bytes, start, 0x6F, 0x6E, 0x6C, 0x79) { return WebCore.CSSValueID.Only.rawValue }
            if eqLower4(bytes, start, 0x6C, 0x65, 0x66, 0x74) { return 0xFF04 }
            return nil
        case 5:
            if eqLower4(bytes, start, 0x68, 0x6F, 0x76, 0x65) && mqLowerASCII(bytes[start + 4]) == 0x72 {
                return WebCore.CSSValueID.Hover.rawValue
            }
            if eqLower4(bytes, start, 0x6C, 0x69, 0x67, 0x68) && mqLowerASCII(bytes[start + 4]) == 0x74 {
                return WebCore.CSSValueID.Light.rawValue
            }
            if eqLower4(bytes, start, 0x70, 0x61, 0x67, 0x65) && mqLowerASCII(bytes[start + 4]) == 0x64 {
                return WebCore.CSSValueID.Paged.rawValue
            }
            if eqLower4(bytes, start, 0x72, 0x69, 0x67, 0x68) && mqLowerASCII(bytes[start + 4]) == 0x74 {
                return 0xFF02
            }
            return nil
        case 8:
            if eqLower4(bytes, start, 0x70, 0x6F, 0x72, 0x74)
                && eqLower4(bytes, start + 4, 0x72, 0x61, 0x69, 0x74)
            {
                return WebCore.CSSValueID.Portrait.rawValue
            }
            if eqLower4(bytes, start, 0x73, 0x74, 0x61, 0x6E)
                && eqLower4(bytes, start + 4, 0x64, 0x61, 0x72, 0x64)
            {
                return WebCore.CSSValueID.Standard.rawValue
            }
            if eqLower4(bytes, start, 0x69, 0x6E, 0x76, 0x65)
                && eqLower4(bytes, start + 4, 0x72, 0x74, 0x65, 0x64)
            {
                return WebCore.CSSValueID.Inverted.rawValue
            }
            return nil
        case 9:
            if eqLower4(bytes, start, 0x6C, 0x61, 0x6E, 0x64)
                && eqLower4(bytes, start + 4, 0x73, 0x63, 0x61, 0x70)
                && mqLowerASCII(bytes[start + 8]) == 0x65
            {
                return WebCore.CSSValueID.Landscape.rawValue
            }
        default:
            break
        }
        var lowerBuf: [UInt8] = []
        lowerBuf.reserveCapacity(len)
        for k in start..<end {
            lowerBuf.append(mqLowerASCII(bytes[k]))
        }
        return keywordId(forLower: Swift.String(decoding: lowerBuf, as: Unicode.UTF8.self))
    }

    static func keywordId(forLower lower: Swift.String) -> UInt16? {
        switch lower {
        case "none": return WebCore.CSSValueID.None.rawValue
        case "hover": return WebCore.CSSValueID.Hover.rawValue
        case "fine": return WebCore.CSSValueID.Fine.rawValue
        case "coarse": return WebCore.CSSValueID.Coarse.rawValue
        case "srgb": return WebCore.CSSValueID.SRGB.rawValue
        case "p3": return WebCore.CSSValueID.P3.rawValue
        case "rec2020": return WebCore.CSSValueID.Rec2020.rawValue
        case "continuous": return WebCore.CSSValueID.Continuous.rawValue
        case "folded": return WebCore.CSSValueID.Folded.rawValue
        case "standard": return WebCore.CSSValueID.Standard.rawValue
        case "high": return WebCore.CSSValueID.High.rawValue
        case "active": return WebCore.CSSValueID.Active.rawValue
        case "inverted": return WebCore.CSSValueID.Inverted.rawValue
        case "landscape": return WebCore.CSSValueID.Landscape.rawValue
        case "portrait": return WebCore.CSSValueID.Portrait.rawValue
        case "no-preference": return WebCore.CSSValueID.NoPreference.rawValue
        case "more": return WebCore.CSSValueID.More.rawValue
        case "less": return WebCore.CSSValueID.Less.rawValue
        case "custom": return WebCore.CSSValueID.Custom.rawValue
        case "prefers": return WebCore.CSSValueID.Prefers.rawValue
        case "reduce": return WebCore.CSSValueID.Reduce.rawValue
        case "interlace": return WebCore.CSSValueID.Interlace.rawValue
        case "progressive": return WebCore.CSSValueID.Progressive.rawValue
        case "initial-only": return WebCore.CSSValueID.InitialOnly.rawValue
        case "enabled": return WebCore.CSSValueID.Enabled.rawValue
        case "slow": return WebCore.CSSValueID.Slow.rawValue
        case "fast": return WebCore.CSSValueID.Fast.rawValue
        case "fullscreen": return WebCore.CSSValueID.Fullscreen.rawValue
        case "standalone": return WebCore.CSSValueID.Standalone.rawValue
        case "minimal-ui": return WebCore.CSSValueID.MinimalUi.rawValue
        case "browser": return WebCore.CSSValueID.Browser.rawValue
        #if ENABLE_DOCUMENT_PIP
        case "picture-in-picture": return WebCore.CSSValueID.PictureInPicture.rawValue
        #endif
        case "scroll": return WebCore.CSSValueID.Scroll.rawValue
        case "paged": return WebCore.CSSValueID.Paged.rawValue
        case "light": return WebCore.CSSValueID.Light.rawValue
        case "dark": return WebCore.CSSValueID.Dark.rawValue
        case "not": return WebCore.CSSValueID.Not.rawValue
        case "only": return WebCore.CSSValueID.Only.rawValue
        case "and": return WebCore.CSSValueID.And.rawValue
        case "or": return WebCore.CSSValueID.Or.rawValue
        case "top": return 0xFF01
        case "right": return 0xFF02
        case "bottom": return 0xFF03
        case "left": return 0xFF04
        case "block-start": return 0xFF05
        case "inline-start": return 0xFF06
        case "block-end": return 0xFF07
        case "inline-end": return 0xFF08
        case "x": return 0xFF09
        case "y": return 0xFF0A
        case "block": return 0xFF0B
        case "inline": return 0xFF0C
        case "both": return 0xFF0D
        case "auto": return 0xFF0E
        default: return nil
        }
    }

    static func keywordText(forId id: UInt16) -> Swift.String {
        if id == WebCore.CSSValueID.None.rawValue { return "none" }
        if id == WebCore.CSSValueID.Hover.rawValue { return "hover" }
        if id == WebCore.CSSValueID.Fine.rawValue { return "fine" }
        if id == WebCore.CSSValueID.Coarse.rawValue { return "coarse" }
        if id == WebCore.CSSValueID.SRGB.rawValue { return "srgb" }
        if id == WebCore.CSSValueID.P3.rawValue { return "p3" }
        if id == WebCore.CSSValueID.Rec2020.rawValue { return "rec2020" }
        if id == WebCore.CSSValueID.Continuous.rawValue { return "continuous" }
        if id == WebCore.CSSValueID.Folded.rawValue { return "folded" }
        if id == WebCore.CSSValueID.Standard.rawValue { return "standard" }
        if id == WebCore.CSSValueID.High.rawValue { return "high" }
        if id == WebCore.CSSValueID.Active.rawValue { return "active" }
        if id == WebCore.CSSValueID.Inverted.rawValue { return "inverted" }
        if id == WebCore.CSSValueID.Landscape.rawValue { return "landscape" }
        if id == WebCore.CSSValueID.Portrait.rawValue { return "portrait" }
        if id == WebCore.CSSValueID.NoPreference.rawValue { return "no-preference" }
        if id == WebCore.CSSValueID.More.rawValue { return "more" }
        if id == WebCore.CSSValueID.Less.rawValue { return "less" }
        if id == WebCore.CSSValueID.Custom.rawValue { return "custom" }
        if id == WebCore.CSSValueID.Prefers.rawValue { return "prefers" }
        if id == WebCore.CSSValueID.Reduce.rawValue { return "reduce" }
        if id == WebCore.CSSValueID.Interlace.rawValue { return "interlace" }
        if id == WebCore.CSSValueID.Progressive.rawValue { return "progressive" }
        if id == WebCore.CSSValueID.InitialOnly.rawValue { return "initial-only" }
        if id == WebCore.CSSValueID.Enabled.rawValue { return "enabled" }
        if id == WebCore.CSSValueID.Slow.rawValue { return "slow" }
        if id == WebCore.CSSValueID.Fast.rawValue { return "fast" }
        if id == WebCore.CSSValueID.Fullscreen.rawValue { return "fullscreen" }
        if id == WebCore.CSSValueID.Standalone.rawValue { return "standalone" }
        if id == WebCore.CSSValueID.MinimalUi.rawValue { return "minimal-ui" }
        if id == WebCore.CSSValueID.Browser.rawValue { return "browser" }
        #if ENABLE_DOCUMENT_PIP
        if id == WebCore.CSSValueID.PictureInPicture.rawValue { return "picture-in-picture" }
        #endif
        if id == WebCore.CSSValueID.Scroll.rawValue { return "scroll" }
        if id == WebCore.CSSValueID.Paged.rawValue { return "paged" }
        if id == WebCore.CSSValueID.Light.rawValue { return "light" }
        if id == WebCore.CSSValueID.Dark.rawValue { return "dark" }
        switch id {
        case 0xFF01: return "top"
        case 0xFF02: return "right"
        case 0xFF03: return "bottom"
        case 0xFF04: return "left"
        case 0xFF05: return "block-start"
        case 0xFF06: return "inline-start"
        case 0xFF07: return "block-end"
        case 0xFF08: return "inline-end"
        case 0xFF09: return "x"
        case 0xFF0A: return "y"
        case 0xFF0B: return "block"
        case 0xFF0C: return "inline"
        case 0xFF0D: return "both"
        case 0xFF0E: return "auto"
        default: return ""
        }
    }
}

enum MediaQueryFeaturesTable {
    static func dynamicDependencies(for featureId: GenericMQFeatureId) -> GenericMQDynamicDeps {
        switch featureId {
        case .aspectRatio, .height, .orientation, .width:
            return .viewport
        case .prefersDarkInterface, .prefersColorScheme:
            return .appearance
        case .invertedColors, .monochrome, .prefersContrast, .prefersReducedMotion:
            return .accessibility
        default:
            return []
        }
    }

    static func canonicalFeatureName(for featureId: GenericMQFeatureId) -> Swift.String {
        switch featureId {
        case .none: return ""
        case .animation: return "-webkit-animation"
        case .anyHover: return "any-hover"
        case .anyPointer: return "any-pointer"
        case .aspectRatio: return "aspect-ratio"
        case .color: return "color"
        case .colorGamut: return "color-gamut"
        case .colorIndex: return "color-index"
        case .deviceAspectRatio: return "device-aspect-ratio"
        case .deviceHeight: return "device-height"
        case .devicePixelRatio: return "-webkit-device-pixel-ratio"
        case .devicePosture: return "device-posture"
        case .deviceWidth: return "device-width"
        case .displayMode: return "display-mode"
        case .dynamicRange: return "dynamic-range"
        case .forcedColors: return "forced-colors"
        case .grid: return "grid"
        case .height: return "height"
        case .horizontalViewportSegments: return "horizontal-viewport-segments"
        case .hover: return "hover"
        case .invertedColors: return "inverted-colors"
        case .monochrome: return "monochrome"
        case .orientation: return "orientation"
        case .overflowBlock: return "overflow-block"
        case .overflowInline: return "overflow-inline"
        case .pointer: return "pointer"
        case .prefersColorScheme: return "prefers-color-scheme"
        case .prefersContrast: return "prefers-contrast"
        case .prefersDarkInterface: return "prefers-dark-interface"
        case .prefersReducedMotion: return "prefers-reduced-motion"
        case .resolution: return "resolution"
        case .scan: return "scan"
        case .scripting: return "scripting"
        case .transform2d: return "-webkit-transform-2d"
        case .transform3d: return "-webkit-transform-3d"
        case .transition: return "-webkit-transition"
        case .update: return "update"
        case .verticalViewportSegments: return "vertical-viewport-segments"
        case .videoPlayableInline: return "-webkit-video-playable-inline"
        case .width: return "width"
        }
    }

    private static let canonicalUnprefixedUTF8: [[UInt8]] = {
        var table: [[UInt8]] = []
        table.reserveCapacity(40)
        var raw: UInt8 = 0
        while raw <= 39 {
            if let fid = GenericMQFeatureId(rawValue: raw) {
                let full = canonicalFeatureName(for: fid)
                let bytes = Array(full.utf8)
                if bytes.count > 8 && bytes[0] == 0x2D && bytes[1] == 0x77 {
                    table.append(Array(bytes[8...]))
                } else {
                    table.append(bytes)
                }
            } else {
                table.append([])
            }
            raw &+= 1
        }
        return table
    }()

    @inline(always)
    private static func hasWebkitPrefix(_ bytes: Span<UInt8>, at s: Int, end: Int) -> Bool {
        end - s > 8
            && bytes[s] == 0x2D
            && mqLowerASCII(bytes[s + 1]) == 0x77
            && mqLowerASCII(bytes[s + 2]) == 0x65
            && mqLowerASCII(bytes[s + 3]) == 0x62
            && mqLowerASCII(bytes[s + 4]) == 0x6B
            && mqLowerASCII(bytes[s + 5]) == 0x69
            && mqLowerASCII(bytes[s + 6]) == 0x74
            && bytes[s + 7] == 0x2D
    }

    static func lookupUTF8(
        _ bytes: Span<UInt8>,
        start rawStart: Int,
        end: Int,
        allowMinMaxPrefix: Bool,
        context: GenericMQParserContext
    ) -> (schema: GenericMQFeatureSchema, op: GenericMQComparisonOp)? {
        guard end - rawStart >= 4 else { return nil }
        if bytes[rawStart] == 0x2D && bytes[rawStart + 1] == 0x2D {
            return nil
        }

        var s = rawStart
        var op: GenericMQComparisonOp = .equal
        var webkitPrefixed = false

        if allowMinMaxPrefix {
            if end - s > 4 && mqLowerASCII(bytes[s]) == 0x6D && bytes[s + 3] == 0x2D {
                let b1 = mqLowerASCII(bytes[s + 1])
                let b2 = mqLowerASCII(bytes[s + 2])
                if b1 == 0x69 && b2 == 0x6E {
                    s += 4
                    op = .greaterThanOrEqual
                } else if b1 == 0x61 && b2 == 0x78 {
                    s += 4
                    op = .lessThanOrEqual
                }
            } else if hasWebkitPrefix(bytes, at: s, end: end) {
                s += 8
                webkitPrefixed = true
                if end - s > 4 && mqLowerASCII(bytes[s]) == 0x6D && bytes[s + 3] == 0x2D {
                    let b1 = mqLowerASCII(bytes[s + 1])
                    let b2 = mqLowerASCII(bytes[s + 2])
                    if b1 == 0x69 && b2 == 0x6E {
                        s += 4
                        op = .greaterThanOrEqual
                    } else if b1 == 0x61 && b2 == 0x78 {
                        s += 4
                        op = .lessThanOrEqual
                    }
                }
            }
        }

        if !webkitPrefixed && hasWebkitPrefix(bytes, at: s, end: end) {
            s += 8
            webkitPrefixed = true
        }

        let len = end - s
        guard len >= 4 else { return nil }
        let b0 = mqLowerASCII(bytes[s])
        let candidate: GenericMQFeatureId?

        if webkitPrefixed {
            switch len {
            case 9: candidate = (b0 == 0x61) ? .animation : nil
            case 10: candidate = (b0 == 0x74) ? .transition : nil
            case 12:
                if b0 == 0x74 {
                    let b10 = mqLowerASCII(bytes[s + 10])
                    candidate = (b10 == 0x32) ? .transform2d : ((b10 == 0x33) ? .transform3d : nil)
                } else {
                    candidate = nil
                }
            case 18: candidate = (b0 == 0x64) ? .devicePixelRatio : nil
            case 21: candidate = (b0 == 0x76) ? .videoPlayableInline : nil
            default: candidate = nil
            }
        } else {
            switch len {
            case 4:
                candidate = (b0 == 0x67) ? .grid : ((b0 == 0x73) ? .scan : nil)
            case 5:
                switch b0 {
                case 0x77: candidate = .width
                case 0x63: candidate = .color
                case 0x68: candidate = .hover
                default: candidate = nil
                }
            case 6:
                candidate = (b0 == 0x68) ? .height : ((b0 == 0x75) ? .update : nil)
            case 7:
                candidate = (b0 == 0x70) ? .pointer : nil
            case 9:
                candidate = (b0 == 0x61) ? .anyHover : ((b0 == 0x73) ? .scripting : nil)
            case 10:
                candidate = (b0 == 0x6D) ? .monochrome : ((b0 == 0x72) ? .resolution : nil)
            case 11:
                switch b0 {
                case 0x61: candidate = .anyPointer
                case 0x6F: candidate = .orientation
                case 0x63:
                    let b6 = mqLowerASCII(bytes[s + 6])
                    candidate = (b6 == 0x67) ? .colorGamut : ((b6 == 0x69) ? .colorIndex : nil)
                default:
                    candidate = nil
                }
            case 12:
                if b0 == 0x61 {
                    candidate = .aspectRatio
                } else if b0 == 0x64 {
                    let b1 = mqLowerASCII(bytes[s + 1])
                    candidate = (b1 == 0x65) ? .deviceWidth : ((b1 == 0x69) ? .displayMode : nil)
                } else {
                    candidate = nil
                }
            case 13:
                if b0 == 0x66 {
                    candidate = .forcedColors
                } else if b0 == 0x64 {
                    let b1 = mqLowerASCII(bytes[s + 1])
                    candidate = (b1 == 0x65) ? .deviceHeight : ((b1 == 0x79) ? .dynamicRange : nil)
                } else {
                    candidate = nil
                }
            case 14:
                candidate = (b0 == 0x64) ? .devicePosture : ((b0 == 0x6F) ? .overflowBlock : nil)
            case 15:
                candidate = (b0 == 0x69) ? .invertedColors : ((b0 == 0x6F) ? .overflowInline : nil)
            case 16:
                candidate = (b0 == 0x70) ? .prefersContrast : nil
            case 19:
                candidate = (b0 == 0x64) ? .deviceAspectRatio : nil
            case 20:
                candidate = (b0 == 0x70) ? .prefersColorScheme : nil
            case 22:
                if b0 == 0x70 {
                    let b8 = mqLowerASCII(bytes[s + 8])
                    candidate = (b8 == 0x64) ? .prefersDarkInterface : ((b8 == 0x72) ? .prefersReducedMotion : nil)
                } else {
                    candidate = nil
                }
            case 26:
                candidate = (b0 == 0x76) ? .verticalViewportSegments : nil
            case 28:
                candidate = (b0 == 0x68) ? .horizontalViewportSegments : nil
            default:
                candidate = nil
            }
        }

        guard let fid = candidate else { return nil }
        let expected = canonicalUnprefixedUTF8[Int(fid.rawValue)]
        guard expected.count == len else { return nil }
        for k in 0..<len where mqLowerASCII(bytes[s + k]) != expected[k] {
            return nil
        }
        guard let validSchema = schema(forFeatureId: fid, context: context) else {
            return nil
        }
        return (validSchema, op)
    }

    static func schema(
        forFeatureId fid: GenericMQFeatureId,
        context: GenericMQParserContext
    ) -> GenericMQFeatureSchema? {
        switch fid {
        case .none:
            return nil
        case .animation, .grid, .transform2d, .transform3d, .transition, .videoPlayableInline:
            return GenericMQFeatureSchema(
                featureId: fid,
                type: .discrete,
                valueType: .integer,
                dependencies: []
            )
        case .anyHover, .hover:
            return GenericMQFeatureSchema(
                featureId: fid,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.Hover.rawValue
            )
        case .anyPointer, .pointer:
            return GenericMQFeatureSchema(
                featureId: fid,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.Fine.rawValue,
                k2: WebCore.CSSValueID.Coarse.rawValue
            )
        case .aspectRatio:
            return GenericMQFeatureSchema(
                featureId: .aspectRatio,
                type: .range,
                valueType: .ratio,
                dependencies: .viewport
            )
        case .color, .colorIndex:
            return GenericMQFeatureSchema(
                featureId: fid,
                type: .range,
                valueType: .integer,
                dependencies: []
            )
        case .colorGamut:
            return GenericMQFeatureSchema(
                featureId: .colorGamut,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.SRGB.rawValue,
                k1: WebCore.CSSValueID.P3.rawValue,
                k2: WebCore.CSSValueID.Rec2020.rawValue
            )
        case .deviceAspectRatio:
            return GenericMQFeatureSchema(
                featureId: .deviceAspectRatio,
                type: .range,
                valueType: .ratio,
                dependencies: []
            )
        case .deviceHeight, .deviceWidth:
            return GenericMQFeatureSchema(
                featureId: fid,
                type: .range,
                valueType: .length,
                dependencies: []
            )
        case .devicePixelRatio:
            return GenericMQFeatureSchema(
                featureId: .devicePixelRatio,
                type: .range,
                valueType: .number,
                dependencies: []
            )
        case .devicePosture:
            return GenericMQFeatureSchema(
                featureId: .devicePosture,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.Continuous.rawValue,
                k1: WebCore.CSSValueID.Folded.rawValue
            )
        case .displayMode:
            #if ENABLE_APPLICATION_MANIFEST
            #if ENABLE_DOCUMENT_PIP
            let pipId = WebCore.CSSValueID.PictureInPicture.rawValue
            #else
            let pipId: UInt16 = 0
            #endif
            return GenericMQFeatureSchema(
                featureId: .displayMode,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.Fullscreen.rawValue,
                k1: WebCore.CSSValueID.Standalone.rawValue,
                k2: WebCore.CSSValueID.MinimalUi.rawValue,
                k3: WebCore.CSSValueID.Browser.rawValue,
                k4: pipId
            )
            #else
            return nil
            #endif
        case .dynamicRange:
            return GenericMQFeatureSchema(
                featureId: .dynamicRange,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.Standard.rawValue,
                k1: WebCore.CSSValueID.High.rawValue
            )
        case .forcedColors:
            return GenericMQFeatureSchema(
                featureId: .forcedColors,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.Active.rawValue
            )
        case .height, .width:
            return GenericMQFeatureSchema(
                featureId: fid,
                type: .range,
                valueType: .length,
                dependencies: .viewport
            )
        case .horizontalViewportSegments, .verticalViewportSegments:
            guard context.viewportSegmentsAPIEnabled else { return nil }
            return GenericMQFeatureSchema(
                featureId: fid,
                type: .range,
                valueType: .integer,
                dependencies: []
            )
        case .invertedColors:
            return GenericMQFeatureSchema(
                featureId: .invertedColors,
                type: .discrete,
                valueType: .identifier,
                dependencies: .accessibility,
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.Inverted.rawValue
            )
        case .monochrome:
            return GenericMQFeatureSchema(
                featureId: .monochrome,
                type: .range,
                valueType: .integer,
                dependencies: .accessibility
            )
        case .orientation:
            return GenericMQFeatureSchema(
                featureId: .orientation,
                type: .discrete,
                valueType: .identifier,
                dependencies: .viewport,
                k0: WebCore.CSSValueID.Landscape.rawValue,
                k1: WebCore.CSSValueID.Portrait.rawValue
            )
        case .overflowBlock:
            return GenericMQFeatureSchema(
                featureId: .overflowBlock,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.Scroll.rawValue,
                k2: WebCore.CSSValueID.Paged.rawValue
            )
        case .overflowInline:
            return GenericMQFeatureSchema(
                featureId: .overflowInline,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.Scroll.rawValue
            )
        case .prefersColorScheme:
            #if ENABLE_DARK_MODE_CSS
            return GenericMQFeatureSchema(
                featureId: .prefersColorScheme,
                type: .discrete,
                valueType: .identifier,
                dependencies: .appearance,
                k0: WebCore.CSSValueID.Light.rawValue,
                k1: WebCore.CSSValueID.Dark.rawValue
            )
            #else
            return nil
            #endif
        case .prefersContrast:
            return GenericMQFeatureSchema(
                featureId: .prefersContrast,
                type: .discrete,
                valueType: .identifier,
                dependencies: .accessibility,
                k0: WebCore.CSSValueID.NoPreference.rawValue,
                k1: WebCore.CSSValueID.More.rawValue,
                k2: WebCore.CSSValueID.Less.rawValue,
                k3: WebCore.CSSValueID.Custom.rawValue
            )
        case .prefersDarkInterface:
            guard context.useSystemAppearance || context.isUASheet else { return nil }
            return GenericMQFeatureSchema(
                featureId: .prefersDarkInterface,
                type: .discrete,
                valueType: .identifier,
                dependencies: .appearance,
                k0: WebCore.CSSValueID.NoPreference.rawValue,
                k1: WebCore.CSSValueID.Prefers.rawValue
            )
        case .prefersReducedMotion:
            return GenericMQFeatureSchema(
                featureId: .prefersReducedMotion,
                type: .discrete,
                valueType: .identifier,
                dependencies: .accessibility,
                k0: WebCore.CSSValueID.NoPreference.rawValue,
                k1: WebCore.CSSValueID.Reduce.rawValue
            )
        case .resolution:
            return GenericMQFeatureSchema(
                featureId: .resolution,
                type: .range,
                valueType: .resolution,
                dependencies: []
            )
        case .scan:
            return GenericMQFeatureSchema(
                featureId: .scan,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.Interlace.rawValue,
                k1: WebCore.CSSValueID.Progressive.rawValue
            )
        case .scripting:
            return GenericMQFeatureSchema(
                featureId: .scripting,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.InitialOnly.rawValue,
                k2: WebCore.CSSValueID.Enabled.rawValue
            )
        case .update:
            return GenericMQFeatureSchema(
                featureId: .update,
                type: .discrete,
                valueType: .identifier,
                dependencies: [],
                k0: WebCore.CSSValueID.None.rawValue,
                k1: WebCore.CSSValueID.Slow.rawValue,
                k2: WebCore.CSSValueID.Fast.rawValue
            )
        }
    }
}

enum GenericMediaQueryParser {
    static func consumeCondition(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> GenericMQCondition? {
        if let firstTok = range.peek(), range.isIdentLower3(firstTok, 0x6E, 0x6F, 0x74) {
            _ = range.consumeIncludingWhitespace()
            guard let query = consumeQueryInParens(&range, context: context), range.atEnd else {
                return nil
            }
            return GenericMQCondition(logicalOp: .not, queries: [query])
        }

        var queries: [GenericMQNode] = []
        queries.reserveCapacity(4)
        var logicalOp: GenericMQLogicalOp = .and

        repeat {
            if !queries.isEmpty {
                guard let opTok = range.peek(), opTok.kind == .ident else {
                    break
                }
                let op: GenericMQLogicalOp
                if range.isIdentLower3(opTok, 0x61, 0x6E, 0x64) {
                    op = .and
                } else if range.isIdentLower2(opTok, 0x6F, 0x72) {
                    op = .or
                } else {
                    break
                }
                _ = range.consumeIncludingWhitespace()
                if queries.count > 1 && logicalOp != op {
                    return nil
                }
                logicalOp = op
            }

            guard let query = consumeQueryInParens(&range, context: context) else {
                return nil
            }
            queries.append(query)
        } while !range.atEnd

        return GenericMQCondition(logicalOp: logicalOp, queries: queries)
    }

    static func consumeQueryInParens(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> GenericMQNode? {
        if let tok = range.peek(), tok.kind == .function {
            let fnName = range.tokenText(tok)
            let functionRange = range.consumeBlock()
            range.consumeWhitespace()
            var validationRange = functionRange
            guard validationRange.consumeAnyValue() else {
                return nil
            }
            return .generalEnclosed(
                name: fnName,
                text: functionRange.serializeCustomProperty()
            )
        }

        guard range.peek()?.kind == .leftParen else {
            return nil
        }

        let originalBlockRange = range.consumeBlock()
        range.consumeWhitespace()

        var blockRange = originalBlockRange
        blockRange.consumeWhitespace()

        var featureRange = blockRange
        if let feature = GenericMQFeatureParser.consumeAndValidateFeature(
            &featureRange,
            context: context
        ) {
            return .feature(feature)
        }

        var conditionRange = blockRange
        if let condition = consumeCondition(&conditionRange, context: context) {
            return .condition(condition)
        }

        var validationRange = originalBlockRange
        guard validationRange.consumeAnyValue() else {
            return nil
        }

        return .generalEnclosed(
            name: "",
            text: originalBlockRange.serializeCustomProperty()
        )
    }
}

enum MediaQueryParserEngine {
    static func mediaQueryCount(_ range: GenericMQTokenCursor) -> Int {
        if range.atEnd {
            return 0
        }
        var commaCount = 0
        var nestingLevel = 0
        for idx in range.index..<range.end {
            let tok = range.tokens[idx]
            switch tok.blockType {
            case .blockStart:
                nestingLevel += 1
            case .blockEnd:
                if nestingLevel > 0 {
                    nestingLevel -= 1
                }
            case .notBlock:
                if nestingLevel == 0 && tok.kind == .comma {
                    commaCount += 1
                }
            }
        }
        return commaCount + 1
    }

    static func parse(
        _ string: Swift.String,
        context: GenericMQParserContext
    ) -> [ParsedMediaQuery] {
        var cursor = GenericMQTokenCursor(source: string)
        return consumeMediaQueryList(&cursor, context: context)
    }

    static func consumeMediaQueryList(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> [ParsedMediaQuery] {
        range.consumeWhitespace()
        if range.atEnd {
            return []
        }

        let exactCapacity = mediaQueryCount(range)
        var list: [ParsedMediaQuery] = []
        list.reserveCapacity(exactCapacity)

        while true {
            let begin = range
            while !range.atEnd && range.peek()?.kind != .comma {
                range.consumeComponentValue()
            }
            var subrange = begin.rangeUntil(range)
            if let query = consumeMediaQuery(&subrange, context: context) {
                list.append(query)
            } else {
                list.append(.notAll)
            }

            if range.atEnd {
                break
            }
            _ = range.consumeIncludingWhitespace()
        }

        return list
    }

    static func parseCondition(
        _ range: GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> ParsedMediaQuery? {
        var cursor = range
        cursor.consumeWhitespace()
        if cursor.atEnd {
            return ParsedMediaQuery(prefix: nil, mediaType: "all", condition: nil)
        }
        guard let condition = GenericMediaQueryParser.consumeCondition(&cursor, context: context) else {
            return nil
        }
        return ParsedMediaQuery(prefix: nil, mediaType: "", condition: condition)
    }

    static func consumeMediaQuery(
        _ range: inout GenericMQTokenCursor,
        context: GenericMQParserContext
    ) -> ParsedMediaQuery? {
        range.consumeWhitespace()
        let saved = range
        if let condition = GenericMediaQueryParser.consumeCondition(&range, context: context) {
            if range.atEnd {
                return ParsedMediaQuery(prefix: nil, mediaType: "", condition: condition)
            }
        }

        range = saved

        let prefix: MediaQueryPrefixKind?
        if let tok = range.peek(), tok.kind == .ident {
            if range.isIdentLower3(tok, 0x6E, 0x6F, 0x74) {
                _ = range.consumeIncludingWhitespace()
                prefix = .not
            } else if range.isIdentLower4(tok, 0x6F, 0x6E, 0x6C, 0x79) {
                _ = range.consumeIncludingWhitespace()
                prefix = .only
            } else {
                prefix = nil
            }
        } else {
            prefix = nil
        }

        guard let typeTok = range.peek(), typeTok.kind == .ident else {
            return nil
        }
        let mediaType = range.tokenLowerText(typeTok)
        if mediaType == "only" || mediaType == "not" || mediaType == "and"
            || mediaType == "or" || mediaType == "layer"
        {
            return nil
        }
        _ = range.consumeIncludingWhitespace()

        if range.atEnd {
            return ParsedMediaQuery(prefix: prefix, mediaType: mediaType, condition: nil)
        }

        guard let andTok = range.peek(), range.isIdentLower3(andTok, 0x61, 0x6E, 0x64) else {
            return nil
        }
        _ = range.consumeIncludingWhitespace()

        guard let condition = GenericMediaQueryParser.consumeCondition(&range, context: context) else {
            return nil
        }
        guard range.atEnd, condition.logicalOp != .or else {
            return nil
        }

        return ParsedMediaQuery(prefix: prefix, mediaType: mediaType, condition: condition)
    }
}

struct GenericMQConversionData: Equatable, BitwiseCopyable {
    var fontSizePx: Double = 16.0
    var rootFontSizePx: Double = 16.0
    var xHeightPx: Double = 8.0
    var rootXHeightPx: Double = 8.0
    var capHeightPx: Double = 11.2
    var rootCapHeightPx: Double = 11.2
    var chWidthPx: Double = 8.0
    var rootChWidthPx: Double = 8.0
    var icWidthPx: Double = 16.0
    var rootIcWidthPx: Double = 16.0
    var lineHeightPx: Double = 19.2
    var rootLineHeightPx: Double = 19.2
    var viewportWidthPx: Double = 0.0
    var viewportHeightPx: Double = 0.0
    var smallViewportWidthPx: Double = 0.0
    var smallViewportHeightPx: Double = 0.0
    var largeViewportWidthPx: Double = 0.0
    var largeViewportHeightPx: Double = 0.0
    var dynamicViewportWidthPx: Double = 0.0
    var dynamicViewportHeightPx: Double = 0.0
    var containerWidthPx: Double = -1.0
    var containerHeightPx: Double = -1.0
    var containerInlinePx: Double = -1.0
    var containerBlockPx: Double = -1.0
    var isViewportHorizontalWritingMode: Bool = true

    func lengthUnitToPx(_ value: Double, unit: GenericMQLengthUnit) -> Double? {
        if let fixed = unit.canonicalPixelsFactor {
            return value * fixed
        }
        let svw = smallViewportWidthPx > 0 ? smallViewportWidthPx : viewportWidthPx
        let svh = smallViewportHeightPx > 0 ? smallViewportHeightPx : viewportHeightPx
        let lvw = largeViewportWidthPx > 0 ? largeViewportWidthPx : viewportWidthPx
        let lvh = largeViewportHeightPx > 0 ? largeViewportHeightPx : viewportHeightPx
        let dvw = dynamicViewportWidthPx > 0 ? dynamicViewportWidthPx : viewportWidthPx
        let dvh = dynamicViewportHeightPx > 0 ? dynamicViewportHeightPx : viewportHeightPx
        let cw = containerWidthPx >= 0 ? containerWidthPx : svw
        let ch = containerHeightPx >= 0 ? containerHeightPx : svh
        let ci = containerInlinePx >= 0 ? containerInlinePx : (isViewportHorizontalWritingMode ? cw : ch)
        let cb = containerBlockPx >= 0 ? containerBlockPx : (isViewportHorizontalWritingMode ? ch : cw)

        switch unit {
        case .em: return value * fontSizePx
        case .rem: return value * rootFontSizePx
        case .ex: return value * xHeightPx
        case .rex: return value * rootXHeightPx
        case .cap: return value * capHeightPx
        case .rcap: return value * rootCapHeightPx
        case .ch: return value * chWidthPx
        case .rch: return value * rootChWidthPx
        case .ic: return value * icWidthPx
        case .ric: return value * rootIcWidthPx
        case .lh: return value * lineHeightPx
        case .rlh: return value * rootLineHeightPx
        case .vw: return value * viewportWidthPx * 0.01
        case .vh: return value * viewportHeightPx * 0.01
        case .vi: return value * (isViewportHorizontalWritingMode ? viewportWidthPx : viewportHeightPx) * 0.01
        case .vb: return value * (isViewportHorizontalWritingMode ? viewportHeightPx : viewportWidthPx) * 0.01
        case .vmin: return value * min(viewportWidthPx, viewportHeightPx) * 0.01
        case .vmax: return value * max(viewportWidthPx, viewportHeightPx) * 0.01
        case .svw: return value * svw * 0.01
        case .svh: return value * svh * 0.01
        case .svi: return value * (isViewportHorizontalWritingMode ? svw : svh) * 0.01
        case .svb: return value * (isViewportHorizontalWritingMode ? svh : svw) * 0.01
        case .svmin: return value * min(svw, svh) * 0.01
        case .svmax: return value * max(svw, svh) * 0.01
        case .lvw: return value * lvw * 0.01
        case .lvh: return value * lvh * 0.01
        case .lvi: return value * (isViewportHorizontalWritingMode ? lvw : lvh) * 0.01
        case .lvb: return value * (isViewportHorizontalWritingMode ? lvh : lvw) * 0.01
        case .lvmin: return value * min(lvw, lvh) * 0.01
        case .lvmax: return value * max(lvw, lvh) * 0.01
        case .dvw: return value * dvw * 0.01
        case .dvh: return value * dvh * 0.01
        case .dvi: return value * (isViewportHorizontalWritingMode ? dvw : dvh) * 0.01
        case .dvb: return value * (isViewportHorizontalWritingMode ? dvh : dvw) * 0.01
        case .dvmin: return value * min(dvw, dvh) * 0.01
        case .dvmax: return value * max(dvw, dvh) * 0.01
        case .cqw: return value * cw * 0.01
        case .cqh: return value * ch * 0.01
        case .cqi: return value * ci * 0.01
        case .cqb: return value * cb * 0.01
        case .cqmin: return value * min(ci, cb) * 0.01
        case .cqmax: return value * max(ci, cb) * 0.01
        default:
            return value
        }
    }

    func evaluateCalc(_ expr: GenericMQCalcExpr) -> Double? {
        switch expr {
        case .number(let v, _):
            return v
        case .length(let v, let unit):
            return lengthUnitToPx(v, unit: unit)
        case .resolution(let v, let unit):
            return v * unit.dppxFactor
        case .percentage(let v):
            return v
        case .env(_, let fb):
            if let fallback = fb {
                return evaluateCalc(fallback)
            }
            return 0.0
        case .negate(let sub):
            guard let v = evaluateCalc(sub) else { return nil }
            return -v
        case .sum(let items):
            var acc = 0.0
            for item in items {
                guard let v = evaluateCalc(item) else { return nil }
                acc += v
            }
            return acc
        case .product(let items):
            var acc = 1.0
            for item in items {
                guard let v = evaluateCalc(item) else { return nil }
                acc *= v
            }
            return acc
        case .invert(let sub):
            guard let v = evaluateCalc(sub) else { return nil }
            return 1.0 / v
        case .min(let items, _):
            guard let first = items.first, var best = evaluateCalc(first) else { return nil }
            if best.isNaN { return .nan }
            for item in items.dropFirst() {
                guard let v = evaluateCalc(item) else { return nil }
                if v.isNaN { return .nan }
                if v < best { best = v }
            }
            return best
        case .max(let items, _):
            guard let first = items.first, var best = evaluateCalc(first) else { return nil }
            if best.isNaN { return .nan }
            for item in items.dropFirst() {
                guard let v = evaluateCalc(item) else { return nil }
                if v.isNaN { return .nan }
                if v > best { best = v }
            }
            return best
        case .clamp(let minExpr, let valExpr, let maxExpr, _):
            guard var v = evaluateCalc(valExpr) else { return nil }
            if v.isNaN { return .nan }
            if let hiExpr = maxExpr {
                guard let hi = evaluateCalc(hiExpr) else { return nil }
                if hi.isNaN { return .nan }
                if v > hi { v = hi }
            }
            if let loExpr = minExpr {
                guard let lo = evaluateCalc(loExpr) else { return nil }
                if lo.isNaN { return .nan }
                if v < lo { v = lo }
            }
            return v
        case .abs(let sub, _):
            guard let v = evaluateCalc(sub) else { return nil }
            return Swift.abs(v)
        case .sign(let sub):
            guard let v = evaluateCalc(sub) else { return nil }
            if v.isNaN || v == 0.0 { return v }
            return v > 0 ? 1.0 : -1.0
        }
    }
}

enum GenericMQEvaluator {
    private enum Side {
        case left
        case right
    }

    /// Converts unzoomed CSS pixels to WebCore `LayoutUnit` raw ticks (`kFixedPointDenominator = 64`).
    @inline(always)
    static func toLayoutUnitRaw(_ px: Double) -> Int32 {
        if px.isNaN {
            return 0
        }
        let scaled = px * 64.0
        if scaled >= Double(Int32.max) {
            return Int32.max
        }
        if scaled <= Double(Int32.min) {
            return Int32.min
        }
        return Int32(scaled)
    }

    static func resolveLengthLayoutTicks(
        _ value: GenericMQValue,
        conversion: GenericMQConversionData
    ) -> Int32? {
        switch value {
        case .integer(let atom), .number(let atom):
            let resolved: Double?
            switch atom {
            case .raw(let v): resolved = v
            case .calc(let expr): resolved = conversion.evaluateCalc(expr)
            }
            guard let num = resolved, num == 0.0 else { return nil }
            return 0
        case .length(let v, let unit):
            guard let px = conversion.lengthUnitToPx(v, unit: unit) else { return nil }
            return toLayoutUnitRaw(px)
        case .lengthCalc(let expr):
            guard let px = conversion.evaluateCalc(expr) else { return nil }
            return toLayoutUnitRaw(px)
        default:
            return nil
        }
    }

    static func resolveNumber(
        _ value: GenericMQValue,
        conversion: GenericMQConversionData
    ) -> Double? {
        switch value {
        case .integer(let atom), .number(let atom):
            switch atom {
            case .raw(let v): return v
            case .calc(let expr): return conversion.evaluateCalc(expr)
            }
        default:
            return nil
        }
    }

    static func resolveInteger(
        _ value: GenericMQValue,
        conversion: GenericMQConversionData
    ) -> Int? {
        guard let num = resolveNumber(value, conversion: conversion) else { return nil }
        if num.isNaN { return 0 }
        let rounded = num.rounded(.toNearestOrAwayFromZero)
        if rounded >= Double(Int32.max) { return Int(Int32.max) }
        if rounded <= Double(Int32.min) { return Int(Int32.min) }
        return Int(Int32(rounded))
    }

    static func resolveResolutionDppx(
        _ value: GenericMQValue,
        conversion: GenericMQConversionData
    ) -> Float? {
        switch value {
        case .resolution(let v, let unit):
            return Float(v * unit.dppxFactor)
        case .resolutionCalc(let expr):
            guard let dppx = conversion.evaluateCalc(expr) else { return nil }
            return Float(max(dppx, 0.0))
        default:
            return nil
        }
    }

    static func resolveRatio(
        _ value: GenericMQValue,
        conversion: GenericMQConversionData
    ) -> (numerator: Double, denominator: Double)? {
        guard case .ratio(let numAtom, let denAtom) = value else { return nil }
        let num: Double
        switch numAtom {
        case .raw(let v): num = v
        case .calc(let expr):
            guard let v = conversion.evaluateCalc(expr) else { return nil }
            num = max(v, 0.0)
        }
        let den: Double
        switch denAtom {
        case .raw(let v): den = v
        case .calc(let expr):
            guard let v = conversion.evaluateCalc(expr) else { return nil }
            den = max(v, 0.0)
        }
        if num.isNaN || den.isNaN { return nil }
        return (num, den)
    }

    static func evaluateLengthFeature(
        _ feature: GenericMQFeature,
        unzoomedLayoutTicks: Int32,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        if feature.leftComparison == nil && feature.rightComparison == nil {
            return GenericMQEvalResult(unzoomedLayoutTicks != 0)
        }
        let leftRes = evaluateLengthComparison(
            unzoomedLayoutTicks,
            comparison: feature.leftComparison,
            side: .left,
            conversion: conversion
        )
        let rightRes = evaluateLengthComparison(
            unzoomedLayoutTicks,
            comparison: feature.rightComparison,
            side: .right,
            conversion: conversion
        )
        return GenericMQEvalResult.kleeneRangeAnd(leftRes, rightRes)
    }

    private static func evaluateLengthComparison(
        _ unzoomedTicks: Int32,
        comparison: GenericMQComparison?,
        side: Side,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        guard let comp = comparison, comp.op != .none else { return .isTrue }
        guard let exprTicks = resolveLengthLayoutTicks(comp.value, conversion: conversion) else {
            return .unknown
        }
        let lhs = (side == .left) ? exprTicks : unzoomedTicks
        let rhs = (side == .left) ? unzoomedTicks : exprTicks
        return GenericMQEvalResult(GenericMQComparisonOp.compare(comp.op, lhs, rhs))
    }

    static func evaluateRatioFeature(
        _ feature: GenericMQFeature,
        width: Float,
        height: Float,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        if feature.leftComparison == nil && feature.rightComparison == nil {
            return GenericMQEvalResult(width != 0)
        }
        let leftRes = evaluateRatioComparison(
            width: width,
            height: height,
            comparison: feature.leftComparison,
            side: .left,
            conversion: conversion
        )
        let rightRes = evaluateRatioComparison(
            width: width,
            height: height,
            comparison: feature.rightComparison,
            side: .right,
            conversion: conversion
        )
        return GenericMQEvalResult.kleeneRangeAnd(leftRes, rightRes)
    }

    private static func evaluateRatioComparison(
        width: Float,
        height: Float,
        comparison: GenericMQComparison?,
        side: Side,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        guard let comp = comparison, comp.op != .none else { return .isTrue }
        guard let ratio = resolveRatio(comp.value, conversion: conversion) else {
            return .unknown
        }
        // Evaluated unfused in Double; zero denominator produces infinity.
        let compA: Double
        let compB: Double
        if ratio.denominator != 0.0 {
            let h = Double(height)
            let w = Double(width)
            compA = h * ratio.numerator
            compB = w * ratio.denominator
        } else {
            compA = 1.0
            compB = 0.0
        }
        let lhs = (side == .left) ? compA : compB
        let rhs = (side == .left) ? compB : compA
        return GenericMQEvalResult(GenericMQComparisonOp.compare(comp.op, lhs, rhs))
    }

    static func evaluateBooleanFeature(
        _ feature: GenericMQFeature,
        currentValue: Bool,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        guard let right = feature.rightComparison, right.op != .none else {
            return GenericMQEvalResult(currentValue)
        }
        guard let expected = resolveInteger(right.value, conversion: conversion) else {
            return .unknown
        }
        if expected != 0 && expected != 1 {
            return .unknown
        }
        return GenericMQEvalResult(expected == (currentValue ? 1 : 0))
    }

    static func evaluateIntegerFeature(
        _ feature: GenericMQFeature,
        currentValue: Int,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        if feature.leftComparison == nil && feature.rightComparison == nil {
            return GenericMQEvalResult(currentValue != 0)
        }
        let leftRes: GenericMQEvalResult
        if let left = feature.leftComparison, left.op != .none {
            guard let expr = resolveInteger(left.value, conversion: conversion) else { return .unknown }
            leftRes = GenericMQEvalResult(GenericMQComparisonOp.compare(left.op, expr, currentValue))
        } else {
            leftRes = .isTrue
        }
        let rightRes: GenericMQEvalResult
        if let right = feature.rightComparison, right.op != .none {
            guard let expr = resolveInteger(right.value, conversion: conversion) else { return .unknown }
            rightRes = GenericMQEvalResult(GenericMQComparisonOp.compare(right.op, currentValue, expr))
        } else {
            rightRes = .isTrue
        }
        return GenericMQEvalResult.kleeneRangeAnd(leftRes, rightRes)
    }

    static func evaluateNumberFeature(
        _ feature: GenericMQFeature,
        currentValue: Double,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        if feature.leftComparison == nil && feature.rightComparison == nil {
            return GenericMQEvalResult(currentValue != 0.0)
        }
        let leftRes: GenericMQEvalResult
        if let left = feature.leftComparison, left.op != .none {
            guard let expr = resolveNumber(left.value, conversion: conversion) else { return .unknown }
            leftRes = GenericMQEvalResult(GenericMQComparisonOp.compare(left.op, expr, currentValue))
        } else {
            leftRes = .isTrue
        }
        let rightRes: GenericMQEvalResult
        if let right = feature.rightComparison, right.op != .none {
            guard let expr = resolveNumber(right.value, conversion: conversion) else { return .unknown }
            rightRes = GenericMQEvalResult(GenericMQComparisonOp.compare(right.op, currentValue, expr))
        } else {
            rightRes = .isTrue
        }
        return GenericMQEvalResult.kleeneRangeAnd(leftRes, rightRes)
    }

    static func evaluateResolutionFeature(
        _ feature: GenericMQFeature,
        currentValue: Float,
        conversion: GenericMQConversionData
    ) -> GenericMQEvalResult {
        if feature.leftComparison == nil && feature.rightComparison == nil {
            return GenericMQEvalResult(currentValue != 0.0)
        }
        let leftRes: GenericMQEvalResult
        if let left = feature.leftComparison, left.op != .none {
            guard let expr = resolveResolutionDppx(left.value, conversion: conversion) else {
                return .unknown
            }
            leftRes = GenericMQEvalResult(GenericMQComparisonOp.compare(left.op, expr, currentValue))
        } else {
            leftRes = .isTrue
        }
        let rightRes: GenericMQEvalResult
        if let right = feature.rightComparison, right.op != .none {
            guard let expr = resolveResolutionDppx(right.value, conversion: conversion) else {
                return .unknown
            }
            rightRes = GenericMQEvalResult(GenericMQComparisonOp.compare(right.op, currentValue, expr))
        } else {
            rightRes = .isTrue
        }
        return GenericMQEvalResult.kleeneRangeAnd(leftRes, rightRes)
    }

    static func evaluateIdentifierFeature(
        _ feature: GenericMQFeature,
        currentValueId: UInt16
    ) -> GenericMQEvalResult {
        guard let right = feature.rightComparison, right.op != .none else {
            let isTruthy =
                currentValueId != WebCore.CSSValueID.None.rawValue
                && currentValueId != WebCore.CSSValueID.NoPreference.rawValue
            return GenericMQEvalResult(isTruthy)
        }
        guard case .keyword(let expectedId) = right.value else {
            return .isFalse
        }
        return GenericMQEvalResult(expectedId == currentValueId)
    }

    static func evaluateIdentifierPairFeature(
        _ feature: GenericMQFeature,
        id0: UInt16 = 0,
        id1: UInt16 = 0
    ) -> GenericMQEvalResult {
        if id0 != 0 && evaluateIdentifierFeature(feature, currentValueId: id0) == .isTrue {
            return .isTrue
        }
        if id1 != 0 && evaluateIdentifierFeature(feature, currentValueId: id1) == .isTrue {
            return .isTrue
        }
        return .isFalse
    }

    static func evaluateCondition(
        _ condition: borrowing GenericMQCondition,
        env: borrowing MediaQueryEnvironment
    ) -> GenericMQEvalResult {
        if condition.queries.isEmpty {
            return .unknown
        }
        switch condition.logicalOp {
        case .not:
            return evaluateNode(condition.queries[0], env: env).negated
        case .and:
            var result: GenericMQEvalResult = .isTrue
            for child in condition.queries {
                let childRes = evaluateNode(child, env: env)
                if childRes == .isFalse {
                    return .isFalse
                }
                if childRes == .unknown {
                    result = .unknown
                }
            }
            return result
        case .or:
            var result: GenericMQEvalResult = .isFalse
            for child in condition.queries {
                let childRes = evaluateNode(child, env: env)
                if childRes == .isTrue {
                    return .isTrue
                }
                if childRes == .unknown {
                    result = .unknown
                }
            }
            return result
        }
    }

    static func evaluateNode(
        _ node: borrowing GenericMQNode,
        env: borrowing MediaQueryEnvironment
    ) -> GenericMQEvalResult {
        switch node {
        case .condition(let cond):
            return evaluateCondition(cond, env: env)
        case .feature(let feat):
            if feat.featureId == .none {
                return .unknown
            }
            return MediaQueryEvaluatorEngine.evaluateMediaFeature(feat, env: env)
        case .generalEnclosed:
            return .unknown
        }
    }
}

enum MediaTypeKind: UInt8, Equatable, BitwiseCopyable {
    case screen = 0
    case print = 1
    case empty = 2
}

struct MediaQueryEnvironment: Equatable, BitwiseCopyable {
    static let flagHasDocument: UInt32 = 1 << 0
    static let flagHasViewAndDocumentElement: UInt32 = 1 << 1
    static let flagQuirkSupportHover: UInt32 = 1 << 2
    static let flagDesktopPointingDevice: UInt32 = 1 << 3
    static let flagPrimaryHoverSupported: UInt32 = 1 << 4
    static let flagAnyHoverSupported: UInt32 = 1 << 5
    static let flagPrimaryPointerFine: UInt32 = 1 << 6
    static let flagPrimaryPointerCoarse: UInt32 = 1 << 7
    static let flagAnyPointerFine: UInt32 = 1 << 8
    static let flagAnyPointerCoarse: UInt32 = 1 << 9
    static let flagQuirkHideCoarsePointer: UInt32 = 1 << 10
    static let flagExtendedColor: UInt32 = 1 << 11
    static let flagSupportsHDR: UInt32 = 1 << 12
    static let flagDevicePostureEnabled: UInt32 = 1 << 13
    static let flagDevicePostureFolded: UInt32 = 1 << 14
    static let flagInvertedColors: UInt32 = 1 << 15
    static let flagMonochrome: UInt32 = 1 << 16
    static let flagQuirkPreventLandscape: UInt32 = 1 << 17
    static let flagUseSystemAppearance: UInt32 = 1 << 18
    static let flagPageUseDarkAppearance: UInt32 = 1 << 19
    static let flagDarkColorScheme: UInt32 = 1 << 20
    static let flagPrefersReducedMotion: UInt32 = 1 << 21
    static let flagCanExecuteScripts: UInt32 = 1 << 22
    static let flagCanRender3DTransforms: UInt32 = 1 << 23
    static let flagAllowsInlineVideo: UInt32 = 1 << 24
    static let flagIsPaginated: UInt32 = 1 << 25
    static let flagIsDocumentPiP: UInt32 = 1 << 26

    var conversion: GenericMQConversionData = GenericMQConversionData()
    var screenDepthPerComponent: Int = 8
    var viewportColumns: Int = 1
    var viewportRows: Int = 1
    var flags: UInt32 = flagHasDocument | flagHasViewAndDocumentElement | flagCanExecuteScripts
    var layoutWidthPx: Float = 0
    var layoutHeightPx: Float = 0
    var unzoomedWidthTicks: Int32 = 0
    var unzoomedHeightTicks: Int32 = 0
    var screenWidthPx: Float = 0
    var screenHeightPx: Float = 0
    var pageDeviceScaleFactor: Float = 1.0
    var viewMediaType: MediaTypeKind = .screen
    var staticConditionResult: GenericMQEvalResult = .isFalse
    var preferredContrastCode: UInt8 = 0
    var manifestDisplayModeCode: UInt8 = 0

    @inline(always)
    func hasFlag(_ mask: UInt32) -> Bool {
        (flags & mask) != 0
    }

    var deviceScaleFactor: Float {
        switch viewMediaType {
        case .screen: return pageDeviceScaleFactor
        case .print: return 3.125
        case .empty: return 0.0
        }
    }
}

enum MediaQueryEvaluatorEngine {
    static func evaluateMediaFeature(
        _ feature: GenericMQFeature,
        env: borrowing MediaQueryEnvironment
    ) -> GenericMQEvalResult {
        let conv = env.conversion
        let flags = env.flags
        switch feature.featureId {
        case .none:
            return .unknown

        case .width:
            return GenericMQEvaluator.evaluateLengthFeature(
                feature,
                unzoomedLayoutTicks: env.unzoomedWidthTicks,
                conversion: conv
            )

        case .height:
            return GenericMQEvaluator.evaluateLengthFeature(
                feature,
                unzoomedLayoutTicks: env.unzoomedHeightTicks,
                conversion: conv
            )

        case .orientation:
            let id: UInt16
            if (flags & MediaQueryEnvironment.flagQuirkPreventLandscape) != 0 {
                id = WebCore.CSSValueID.Portrait.rawValue
            } else {
                let isPortrait = env.layoutHeightPx >= env.layoutWidthPx
                id = isPortrait ? WebCore.CSSValueID.Portrait.rawValue : WebCore.CSSValueID.Landscape.rawValue
            }
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .prefersColorScheme:
            #if ENABLE_DARK_MODE_CSS
            let id =
                (flags & MediaQueryEnvironment.flagDarkColorScheme) != 0
                ? WebCore.CSSValueID.Dark.rawValue
                : WebCore.CSSValueID.Light.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)
            #else
            return .unknown
            #endif

        case .aspectRatio:
            return GenericMQEvaluator.evaluateRatioFeature(
                feature,
                width: env.layoutWidthPx,
                height: env.layoutHeightPx,
                conversion: conv
            )

        case .resolution:
            return GenericMQEvaluator.evaluateResolutionFeature(
                feature,
                currentValue: env.deviceScaleFactor,
                conversion: conv
            )

        case .devicePixelRatio:
            return GenericMQEvaluator.evaluateNumberFeature(
                feature,
                currentValue: Double(env.deviceScaleFactor),
                conversion: conv
            )

        case .hover:
            let hoverMask =
                MediaQueryEnvironment.flagQuirkSupportHover
                | MediaQueryEnvironment.flagDesktopPointingDevice
                | MediaQueryEnvironment.flagPrimaryHoverSupported
            let hover: UInt16 =
                (flags & hoverMask) != 0
                ? WebCore.CSSValueID.Hover.rawValue
                : WebCore.CSSValueID.None.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: hover)

        case .anyHover:
            let hoverMask =
                MediaQueryEnvironment.flagQuirkSupportHover
                | MediaQueryEnvironment.flagDesktopPointingDevice
                | MediaQueryEnvironment.flagAnyHoverSupported
            let hover: UInt16 =
                (flags & hoverMask) != 0
                ? WebCore.CSSValueID.Hover.rawValue
                : WebCore.CSSValueID.None.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: hover)

        case .pointer:
            if (flags & MediaQueryEnvironment.flagDesktopPointingDevice) != 0 {
                return GenericMQEvaluator.evaluateIdentifierFeature(
                    feature,
                    currentValueId: WebCore.CSSValueID.Fine.rawValue
                )
            }
            let hasFine = (flags & MediaQueryEnvironment.flagPrimaryPointerFine) != 0
            let hasCoarse =
                (flags & MediaQueryEnvironment.flagPrimaryPointerCoarse) != 0
                && (flags & MediaQueryEnvironment.flagQuirkHideCoarsePointer) == 0
            if !hasFine && !hasCoarse {
                return GenericMQEvaluator.evaluateIdentifierFeature(
                    feature,
                    currentValueId: WebCore.CSSValueID.None.rawValue
                )
            }
            return GenericMQEvaluator.evaluateIdentifierPairFeature(
                feature,
                id0: hasFine ? WebCore.CSSValueID.Fine.rawValue : 0,
                id1: hasCoarse ? WebCore.CSSValueID.Coarse.rawValue : 0
            )

        case .anyPointer:
            if (flags & MediaQueryEnvironment.flagDesktopPointingDevice) != 0 {
                return GenericMQEvaluator.evaluateIdentifierFeature(
                    feature,
                    currentValueId: WebCore.CSSValueID.Fine.rawValue
                )
            }
            let hasFine = (flags & MediaQueryEnvironment.flagAnyPointerFine) != 0
            let hasCoarse = (flags & MediaQueryEnvironment.flagAnyPointerCoarse) != 0
            if !hasFine && !hasCoarse {
                return GenericMQEvaluator.evaluateIdentifierPairFeature(
                    feature,
                    id0: WebCore.CSSValueID.None.rawValue
                )
            }
            return GenericMQEvaluator.evaluateIdentifierPairFeature(
                feature,
                id0: hasFine ? WebCore.CSSValueID.Fine.rawValue : 0,
                id1: hasCoarse ? WebCore.CSSValueID.Coarse.rawValue : 0
            )

        case .prefersReducedMotion:
            let id =
                (flags & MediaQueryEnvironment.flagPrefersReducedMotion) != 0
                ? WebCore.CSSValueID.Reduce.rawValue
                : WebCore.CSSValueID.NoPreference.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .prefersContrast:
            let id: UInt16
            switch env.preferredContrastCode {
            case 1: id = WebCore.CSSValueID.More.rawValue
            case 2: id = WebCore.CSSValueID.Less.rawValue
            default: id = WebCore.CSSValueID.NoPreference.rawValue
            }
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .prefersDarkInterface:
            let darkMask =
                MediaQueryEnvironment.flagUseSystemAppearance
                | MediaQueryEnvironment.flagPageUseDarkAppearance
            let prefers = (flags & darkMask) == darkMask
            let id = prefers ? WebCore.CSSValueID.Prefers.rawValue : WebCore.CSSValueID.NoPreference.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .color:
            return GenericMQEvaluator.evaluateIntegerFeature(
                feature,
                currentValue: env.screenDepthPerComponent,
                conversion: conv
            )

        case .colorGamut:
            return GenericMQEvaluator.evaluateIdentifierPairFeature(
                feature,
                id0: WebCore.CSSValueID.SRGB.rawValue,
                id1: (flags & MediaQueryEnvironment.flagExtendedColor) != 0 ? WebCore.CSSValueID.P3.rawValue : 0
            )

        case .colorIndex:
            return GenericMQEvaluator.evaluateIntegerFeature(feature, currentValue: 0, conversion: conv)

        case .deviceAspectRatio:
            return GenericMQEvaluator.evaluateRatioFeature(
                feature,
                width: env.screenWidthPx,
                height: env.screenHeightPx,
                conversion: conv
            )

        case .deviceHeight:
            let ticks = GenericMQEvaluator.toLayoutUnitRaw(Double(env.screenHeightPx))
            return GenericMQEvaluator.evaluateLengthFeature(
                feature,
                unzoomedLayoutTicks: ticks,
                conversion: conv
            )

        case .deviceWidth:
            let ticks = GenericMQEvaluator.toLayoutUnitRaw(Double(env.screenWidthPx))
            return GenericMQEvaluator.evaluateLengthFeature(
                feature,
                unzoomedLayoutTicks: ticks,
                conversion: conv
            )

        case .devicePosture:
            guard (flags & MediaQueryEnvironment.flagDevicePostureEnabled) != 0 else {
                return GenericMQEvaluator.evaluateIdentifierPairFeature(feature)
            }
            let posture =
                (flags & MediaQueryEnvironment.flagDevicePostureFolded) != 0
                ? WebCore.CSSValueID.Folded.rawValue
                : WebCore.CSSValueID.Continuous.rawValue
            return GenericMQEvaluator.evaluateIdentifierPairFeature(feature, id0: posture)

        case .displayMode:
            #if ENABLE_APPLICATION_MANIFEST
            #if ENABLE_DOCUMENT_PIP
            if (flags & MediaQueryEnvironment.flagIsDocumentPiP) != 0 {
                return GenericMQEvaluator.evaluateIdentifierPairFeature(
                    feature,
                    id0: WebCore.CSSValueID.PictureInPicture.rawValue
                )
            }
            #endif
            let modeId: UInt16
            switch env.manifestDisplayModeCode {
            case 1: modeId = WebCore.CSSValueID.Fullscreen.rawValue
            case 2: modeId = WebCore.CSSValueID.Standalone.rawValue
            case 3: modeId = WebCore.CSSValueID.MinimalUi.rawValue
            default: modeId = WebCore.CSSValueID.Browser.rawValue
            }
            return GenericMQEvaluator.evaluateIdentifierPairFeature(feature, id0: modeId)
            #else
            return .unknown
            #endif

        case .dynamicRange:
            return GenericMQEvaluator.evaluateIdentifierPairFeature(
                feature,
                id0: WebCore.CSSValueID.Standard.rawValue,
                id1: (flags & MediaQueryEnvironment.flagSupportsHDR) != 0 ? WebCore.CSSValueID.High.rawValue : 0
            )

        case .forcedColors:
            return GenericMQEvaluator.evaluateIdentifierPairFeature(
                feature,
                id0: WebCore.CSSValueID.None.rawValue
            )

        case .grid:
            return GenericMQEvaluator.evaluateBooleanFeature(feature, currentValue: false, conversion: conv)

        case .horizontalViewportSegments:
            return GenericMQEvaluator.evaluateIntegerFeature(
                feature,
                currentValue: env.viewportColumns,
                conversion: conv
            )

        case .verticalViewportSegments:
            return GenericMQEvaluator.evaluateIntegerFeature(
                feature,
                currentValue: env.viewportRows,
                conversion: conv
            )

        case .invertedColors:
            let id =
                (flags & MediaQueryEnvironment.flagInvertedColors) != 0
                ? WebCore.CSSValueID.Inverted.rawValue
                : WebCore.CSSValueID.None.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .monochrome:
            let depth = (flags & MediaQueryEnvironment.flagMonochrome) != 0 ? env.screenDepthPerComponent : 0
            return GenericMQEvaluator.evaluateIntegerFeature(feature, currentValue: depth, conversion: conv)

        case .overflowBlock:
            let isPaged = (env.viewMediaType == .print) || (flags & MediaQueryEnvironment.flagIsPaginated) != 0
            let id = isPaged ? WebCore.CSSValueID.Paged.rawValue : WebCore.CSSValueID.Scroll.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .overflowInline:
            return GenericMQEvaluator.evaluateIdentifierFeature(
                feature,
                currentValueId: WebCore.CSSValueID.Scroll.rawValue
            )

        case .scan:
            return GenericMQEvaluator.evaluateIdentifierPairFeature(feature)

        case .scripting:
            let id =
                env.hasFlag(MediaQueryEnvironment.flagCanExecuteScripts)
                ? WebCore.CSSValueID.Enabled.rawValue
                : WebCore.CSSValueID.None.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .animation, .transform2d, .transition:
            return GenericMQEvaluator.evaluateBooleanFeature(feature, currentValue: true, conversion: conv)

        case .transform3d:
            return GenericMQEvaluator.evaluateBooleanFeature(
                feature,
                currentValue: env.hasFlag(MediaQueryEnvironment.flagCanRender3DTransforms),
                conversion: conv
            )

        case .update:
            let id =
                (env.viewMediaType == .print)
                ? WebCore.CSSValueID.None.rawValue
                : WebCore.CSSValueID.Fast.rawValue
            return GenericMQEvaluator.evaluateIdentifierFeature(feature, currentValueId: id)

        case .videoPlayableInline:
            return GenericMQEvaluator.evaluateBooleanFeature(
                feature,
                currentValue: env.hasFlag(MediaQueryEnvironment.flagAllowsInlineVideo),
                conversion: conv
            )
        }
    }

    static func collectNodeDependencies(
        _ node: GenericMQNode,
        into deps: inout GenericMQDynamicDeps
    ) {
        switch node {
        case .condition(let cond):
            for child in cond.queries {
                collectNodeDependencies(child, into: &deps)
            }
        case .feature(let feat):
            deps.insert(MediaQueryFeaturesTable.dynamicDependencies(for: feat.featureId))
        case .generalEnclosed:
            break
        }
    }
}

enum GenericMQSerializer {
    private static func hexEscape(_ scalarValue: UInt32) -> Swift.String {
        let hexDigits: [UInt8] = [
            0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
            0x38, 0x39, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66,
        ]
        var val = scalarValue
        var rev: [UInt8] = []
        rev.reserveCapacity(6)
        repeat {
            rev.append(hexDigits[Int(val & 0xF)])
            val >>= 4
        } while val > 0
        var out: [UInt8] = []
        out.reserveCapacity(rev.count + 2)
        out.append(0x5C)
        var i = rev.count
        while i > 0 {
            i -= 1
            out.append(rev[i])
        }
        out.append(0x20)
        return Swift.String(decoding: out, as: Unicode.UTF8.self)
    }

    /// W3C CSSOM §2.1 `serialize an identifier` (`WebCore::serializeIdentifier`).
    static func serializeIdentifier(_ ident: Swift.String) -> Swift.String {
        let span = ident.utf8Span.span
        if span.isEmpty {
            return ""
        }
        if span.count == 1 && span[0] == 0x2D {
            return "\\-"
        }
        var isSimpleASCII = true
        let firstByte = span[0]
        if firstByte >= 0x30 && firstByte <= 0x39 {
            isSimpleASCII = false
        } else if firstByte == 0x2D && span.count >= 2 && span[1] >= 0x30 && span[1] <= 0x39 {
            isSimpleASCII = false
        } else {
            for i in span.indices {
                let b = span[i]
                let ok =
                    (b >= 0x61 && b <= 0x7A)
                    || (b >= 0x41 && b <= 0x5A)
                    || (b >= 0x30 && b <= 0x39)
                    || b == 0x2D
                    || b == 0x5F
                if !ok {
                    isSimpleASCII = false
                    break
                }
            }
        }
        if isSimpleASCII {
            return ident
        }

        let scalars = Array(ident.unicodeScalars)
        let firstIsHyphen = (scalars[0].value == 0x2D)
        var out = ""
        out.reserveCapacity(span.count + 4)

        for (index, scalar) in scalars.enumerated() {
            let v = scalar.value
            if v == 0 {
                out.append("\u{FFFD}")
            } else if (v >= 0x01 && v <= 0x1F) || v == 0x7F {
                out += hexEscape(v)
            } else if index == 0 && v >= 0x30 && v <= 0x39 {
                out += hexEscape(v)
            } else if index == 1 && firstIsHyphen && v >= 0x30 && v <= 0x39 {
                out += hexEscape(v)
            } else if v >= 0x80
                || v == 0x2D
                || v == 0x5F
                || (v >= 0x30 && v <= 0x39)
                || (v >= 0x41 && v <= 0x5A)
                || (v >= 0x61 && v <= 0x7A)
            {
                out.unicodeScalars.append(scalar)
            } else {
                out.append("\\")
                out.unicodeScalars.append(scalar)
            }
        }
        return out
    }

    static func serializeNumber(_ value: Double) -> Swift.String {
        if value.isNaN {
            return "NaN"
        }
        if value.isInfinite {
            return value > 0 ? "infinity" : "-infinity"
        }
        if value == 0.0 {
            return "0"
        }
        let rounded = value.rounded(.towardZero)
        if rounded == value && Swift.abs(value) < 9_007_199_254_740_992.0 {
            return Swift.String(Int64(value))
        }
        let scale = 1_000_000.0
        let scaled = (value * scale).rounded() / scale
        let intPart = scaled.rounded(.towardZero)
        if intPart == scaled && Swift.abs(scaled) < 9_007_199_254_740_992.0 {
            return Swift.String(Int64(scaled))
        }
        var text = Swift.String(scaled)
        if text.contains(".") && !text.contains("e") && !text.contains("E") {
            while text.last == "0" {
                text.removeLast()
            }
            if text.last == "." {
                text.removeLast()
            }
        }
        return text
    }

    static func serializeCalcInterior(_ expr: GenericMQCalcExpr) -> Swift.String {
        switch expr {
        case .number(let v, _):
            return serializeNumber(v)
        case .length(let v, let unit):
            return serializeNumber(v) + unit.cssUnitText
        case .resolution(let v, let unit):
            return serializeNumber(v) + unit.cssUnitText
        case .percentage(let v):
            return serializeNumber(v) + "%"
        case .env(let name, let fb):
            if let fallback = fb {
                return "env(" + name + ", " + serializeCalcInterior(fallback) + ")"
            }
            return "env(" + name + ")"
        case .negate(let sub):
            if case .number(let v, _) = sub {
                return serializeNumber(-v)
            }
            return "(-1 * " + serializeCalcInterior(sub) + ")"
        case .sum(let items):
            var out = ""
            out.reserveCapacity(items.count * 12)
            for (idx, item) in items.enumerated() {
                if idx == 0 {
                    out += serializeCalcInterior(item)
                } else if case .negate(let pos) = item {
                    out += " - " + serializeCalcInterior(pos)
                } else if let pos = positiveMagnitudeIfNegativeLeaf(item) {
                    out += " - " + serializeCalcInterior(pos)
                } else {
                    out += " + " + serializeCalcInterior(item)
                }
            }
            return out
        case .product(let items):
            var out = ""
            out.reserveCapacity(items.count * 12)
            for (idx, item) in items.enumerated() {
                if idx == 0 {
                    out += serializeCalcProductOperand(item)
                } else if case .invert(let denom) = item {
                    out += " / " + serializeCalcProductOperand(denom)
                } else {
                    out += " * " + serializeCalcProductOperand(item)
                }
            }
            return out
        case .invert(let sub):
            return "(1 / " + serializeCalcProductOperand(sub) + ")"
        case .min(let items, _):
            return "min(" + items.map { serializeCalcInterior($0) }.joined(separator: ", ") + ")"
        case .max(let items, _):
            return "max(" + items.map { serializeCalcInterior($0) }.joined(separator: ", ") + ")"
        case .clamp(let lo, let val, let hi, _):
            let loStr = lo.map { serializeCalcInterior($0) } ?? "none"
            let valStr = serializeCalcInterior(val)
            let hiStr = hi.map { serializeCalcInterior($0) } ?? "none"
            return "clamp(" + loStr + ", " + valStr + ", " + hiStr + ")"
        case .abs(let sub, _):
            return "abs(" + serializeCalcInterior(sub) + ")"
        case .sign(let sub):
            return "sign(" + serializeCalcInterior(sub) + ")"
        }
    }

    private static func positiveMagnitudeIfNegativeLeaf(_ expr: GenericMQCalcExpr) -> GenericMQCalcExpr? {
        switch expr {
        case .number(let v, let isInt) where v < 0: return .number(-v, isInteger: isInt)
        case .percentage(let v) where v < 0: return .percentage(-v)
        case .length(let v, let u) where v < 0: return .length(-v, u)
        case .resolution(let v, let u) where v < 0: return .resolution(-v, u)
        default: return nil
        }
    }

    private static func serializeCalcProductOperand(_ expr: GenericMQCalcExpr) -> Swift.String {
        if case .sum = expr {
            return "(" + serializeCalcInterior(expr) + ")"
        }
        return serializeCalcInterior(expr)
    }

    static func serializeCalcTopLevel(_ expr: GenericMQCalcExpr) -> Swift.String {
        switch expr {
        case .min, .max, .clamp, .abs, .sign, .env:
            return serializeCalcInterior(expr)
        default:
            return "calc(" + serializeCalcInterior(expr) + ")"
        }
    }

    static func appendNumericAtom(_ atom: GenericMQNumericAtom, into out: inout Swift.String) {
        switch atom {
        case .raw(let v):
            out += serializeNumber(v)
        case .calc(let expr):
            out += serializeCalcTopLevel(expr)
        }
    }

    static func appendValue(_ value: GenericMQValue, into out: inout Swift.String) {
        switch value {
        case .keyword(let valueId):
            out += MediaQueryKeywordTable.keywordText(forId: valueId)
        case .integer(let atom), .number(let atom):
            appendNumericAtom(atom, into: &out)
        case .length(let v, let unit):
            out += serializeNumber(v)
            out += unit.cssUnitText
        case .lengthCalc(let expr):
            out += serializeCalcTopLevel(expr)
        case .resolution(let v, let unit):
            out += serializeNumber(v)
            out += unit.cssUnitText
        case .resolutionCalc(let expr):
            out += serializeCalcTopLevel(expr)
        case .ratio(let num, let den):
            appendNumericAtom(num, into: &out)
            out += " / "
            appendNumericAtom(den, into: &out)
        }
    }

    private static func appendRangeOp(_ op: GenericMQComparisonOp, into out: inout Swift.String) {
        switch op {
        case .lessThan: out += " < "
        case .lessThanOrEqual: out += " <= "
        case .equal: out += " = "
        case .greaterThan: out += " > "
        case .greaterThanOrEqual: out += " >= "
        case .none: out += " "
        }
    }

    static func appendFeature(_ feature: GenericMQFeature, into out: inout Swift.String) {
        let canonical = MediaQueryFeaturesTable.canonicalFeatureName(for: feature.featureId)
        switch feature.syntax {
        case .boolean:
            out += canonical

        case .plain:
            guard let right = feature.rightComparison else {
                out += canonical
                return
            }
            if right.op != .equal && canonical.hasPrefix("-webkit-") {
                out += "-webkit-"
                switch right.op {
                case .lessThanOrEqual: out += "max-"
                case .greaterThanOrEqual: out += "min-"
                case .equal, .lessThan, .greaterThan, .none: break
                }
                out += canonical.dropFirst(8)
            } else {
                switch right.op {
                case .lessThanOrEqual: out += "max-"
                case .greaterThanOrEqual: out += "min-"
                case .equal, .lessThan, .greaterThan, .none: break
                }
                out += canonical
            }
            out += ": "
            appendValue(right.value, into: &out)

        case .range:
            if let left = feature.leftComparison, left.op != .none {
                appendValue(left.value, into: &out)
                appendRangeOp(left.op, into: &out)
            }
            out += canonical
            if let right = feature.rightComparison, right.op != .none {
                appendRangeOp(right.op, into: &out)
                appendValue(right.value, into: &out)
            }
        }
    }

    static func appendNode(_ node: GenericMQNode, into out: inout Swift.String) {
        switch node {
        case .condition(let cond):
            out += "("
            appendCondition(cond, into: &out)
            out += ")"
        case .feature(let feat):
            out += "("
            appendFeature(feat, into: &out)
            out += ")"
        case .generalEnclosed(let name, let text):
            out += name
            out += "("
            out += text
            out += ")"
        }
    }

    static func appendCondition(_ condition: GenericMQCondition, into out: inout Swift.String) {
        if condition.queries.count == 1 && condition.logicalOp == .not {
            out += "not "
            appendNode(condition.queries[0], into: &out)
            return
        }
        let sep = (condition.logicalOp == .and) ? " and " : " or "
        for (idx, item) in condition.queries.enumerated() {
            if idx > 0 {
                out += sep
            }
            appendNode(item, into: &out)
        }
    }

    static func serializeCondition(_ condition: GenericMQCondition) -> Swift.String {
        var out = ""
        out.reserveCapacity(condition.queries.count * 24)
        appendCondition(condition, into: &out)
        return out
    }
}

private func parserContextFromFlags(_ flags: UInt8) -> GenericMQParserContext {
    GenericMQParserContext(
        isUASheet: (flags & (1 << 0)) != 0,
        useSystemAppearance: (flags & (1 << 1)) != 0,
        viewportSegmentsAPIEnabled: (flags & (1 << 2)) != 0
    )
}

private func mqSwiftString(from wtfString: borrowing WTF.String) -> Swift.String {
    if wtfString.isEmpty() {
        return ""
    }
    if wtfString.is8Bit() {
        let characters: Span<WTF.Latin1Character> = wtfString.span8()
        if !characters.isEmpty {
            let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(characters)
            if var text = try? UTF8Span(validating: bytes), text.checkForASCII() {
                return Swift.String(copying: text)
            }
        }
        var scalars = Swift.String.UnicodeScalarView()
        scalars.reserveCapacity(characters.count)
        for index in characters.indices {
            scalars.append(Unicode.Scalar(characters[index].value))
        }
        return Swift.String(scalars)
    }
    let units: Span<UInt16> = wtfString.checkedSpan16()
    var array: [UInt16] = []
    array.reserveCapacity(units.count)
    for index in units.indices {
        array.append(units[index])
    }
    return Swift.String(decoding: array, as: Unicode.UTF16.self)
}

let mqEnvDepViewport: UInt16 = 1 << 0
let mqEnvDepAppearance: UInt16 = 1 << 1
let mqEnvDepAccessibility: UInt16 = 1 << 2
let mqEnvNeedsWidth: UInt16 = 1 << 3
let mqEnvNeedsHeight: UInt16 = 1 << 4
let mqEnvNeedsRootFont: UInt16 = 1 << 5
let mqEnvNeedsElemFont: UInt16 = 1 << 6
let mqEnvNeedsScaleFactor: UInt16 = 1 << 7
let mqEnvNeedsViewMediaType: UInt16 = 1 << 8
let mqEnvNeedsDarkAppearance: UInt16 = 1 << 9
let mqEnvNeedsHoverPointer: UInt16 = 1 << 10
let mqEnvNeedsExtended: UInt16 = 1 << 11
let mqEnvNeedsScreenRect: UInt16 = 1 << 12
let mqEnvNeedsFontMetrics: UInt16 = 1 << 13
let mqEnvNeedsViewportVariants: UInt16 = 1 << 14

enum CompiledQueryOpcode {
    static let isFalse: UInt8 = 1
    static let isTrue: UInt8 = 2
    static let unknown: UInt8 = 3
    static let not: UInt8 = 4
    static let and: UInt8 = 5
    static let or: UInt8 = 6
    static let rangeAnd: UInt8 = 7

    static let width: UInt8 = 10
    static let height: UInt8 = 11
    static let inlineSize: UInt8 = 12
    static let blockSize: UInt8 = 13
    static let orientation: UInt8 = 14
    static let aspectRatio: UInt8 = 15
    static let resolution: UInt8 = 16
    static let prefersColorScheme: UInt8 = 17
    static let hover: UInt8 = 18
    static let anyHover: UInt8 = 19
    static let pointer: UInt8 = 20
    static let anyPointer: UInt8 = 21
    static let prefersReducedMotion: UInt8 = 22
    static let prefersContrast: UInt8 = 23
    static let scripting: UInt8 = 24
    static let update: UInt8 = 25
    static let color: UInt8 = 26
    static let monochrome: UInt8 = 27
    static let colorGamut: UInt8 = 28
    static let dynamicRange: UInt8 = 29
    static let overflowBlock: UInt8 = 30
    static let overflowInline: UInt8 = 31
    static let displayMode: UInt8 = 32
    static let invertedColors: UInt8 = 33
    static let grid: UInt8 = 34
    static let scan: UInt8 = 35
    static let forcedColors: UInt8 = 36
    static let colorIndex: UInt8 = 37
    static let prefersDarkInterface: UInt8 = 38
    static let deviceWidth: UInt8 = 39
    static let deviceHeight: UInt8 = 40
    static let deviceAspectRatio: UInt8 = 41
    static let devicePixelRatio: UInt8 = 42
    static let animation: UInt8 = 43
    static let transform3d: UInt8 = 44
    static let videoPlayableInline: UInt8 = 45
    static let devicePosture: UInt8 = 46
    static let horizontalViewportSegments: UInt8 = 47
    static let verticalViewportSegments: UInt8 = 48
    static let styleCustomProperty: UInt8 = 49
    static let styleDataContinuation: UInt8 = 50

    static let cmpLessThan: UInt8 = 0
    static let cmpLessThanOrEqual: UInt8 = 1
    static let cmpEqual: UInt8 = 2
    static let cmpGreaterThan: UInt8 = 3
    static let cmpGreaterThanOrEqual: UInt8 = 4
    static let cmpBoolean: UInt8 = 5

    static let unitNone: UInt8 = 0
    static let unitPx: UInt8 = 1
    static let unitEm: UInt8 = 2
    static let unitRem: UInt8 = 3
    static let unitVw: UInt8 = 4
    static let unitVh: UInt8 = 5
    static let unitVmin: UInt8 = 6
    static let unitVmax: UInt8 = 7
    static let unitDppx: UInt8 = 8
    static let unitIdent: UInt8 = 9
    static let unitRatio: UInt8 = 10
    static let unitInteger: UInt8 = 11
    static let unitNumber: UInt8 = 12
    static let unitCqw: UInt8 = 13
    static let unitCqh: UInt8 = 14
    static let unitCqi: UInt8 = 15
    static let unitCqb: UInt8 = 16
    static let unitCqmin: UInt8 = 17
    static let unitCqmax: UInt8 = 18

    @inline(always)
    static func packCmpAndUnit(_ cmp: UInt8, _ unit: UInt8) -> UInt8 {
        (cmp & 0x07) | (unit << 3)
    }

    @inline(always)
    static func flipCmp(_ op: GenericMQComparisonOp) -> UInt8? {
        switch op {
        case .lessThan: return cmpGreaterThan
        case .lessThanOrEqual: return cmpGreaterThanOrEqual
        case .equal: return cmpEqual
        case .greaterThan: return cmpLessThan
        case .greaterThanOrEqual: return cmpLessThanOrEqual
        case .none: return nil
        }
    }

    @inline(always)
    static func directCmp(_ op: GenericMQComparisonOp) -> UInt8? {
        switch op {
        case .lessThan: return cmpLessThan
        case .lessThanOrEqual: return cmpLessThanOrEqual
        case .equal: return cmpEqual
        case .greaterThan: return cmpGreaterThan
        case .greaterThanOrEqual: return cmpGreaterThanOrEqual
        case .none: return nil
        }
    }
}

enum CompiledQueryFormatMeta {
    static let featureInlineSize: UInt8 = 40
    static let featureBlockSize: UInt8 = 41

    static let syntaxBoolean: UInt8 = 0
    static let syntaxPlainEqual: UInt8 = 1
    static let syntaxPlainMin: UInt8 = 2
    static let syntaxPlainMax: UInt8 = 3
    static let syntaxRangeRight: UInt8 = 4
    static let syntaxRangeLeft: UInt8 = 5
    static let syntaxRange3Left: UInt8 = 6
    static let syntaxRange3Right: UInt8 = 7

    static let origUnitNone: UInt8 = 0
    static let origUnitNumber: UInt8 = 1
    static let origUnitPx: UInt8 = 2
    static let origUnitEm: UInt8 = 3
    static let origUnitRem: UInt8 = 4
    static let origUnitVw: UInt8 = 5
    static let origUnitVh: UInt8 = 6
    static let origUnitVmin: UInt8 = 7
    static let origUnitVmax: UInt8 = 8
    static let origUnitDppx: UInt8 = 9
    static let origUnitX: UInt8 = 10
    static let origUnitCqw: UInt8 = 11
    static let origUnitCqh: UInt8 = 12
    static let origUnitCqi: UInt8 = 13
    static let origUnitCqb: UInt8 = 14
    static let origUnitCqmin: UInt8 = 15
    static let origUnitCqmax: UInt8 = 16
    static let origUnitIdent: UInt8 = 17
    static let origUnitLossy: UInt8 = 63

    @inline(always)
    static func packLeafReserved(
        featureCode: UInt8,
        syntax: UInt8,
        origUnit: UInt8,
        isCQ: Bool = false
    ) -> UInt32 {
        UInt32(featureCode & 0x3F)
            | (UInt32(syntax & 0x07) << 6)
            | (UInt32(origUnit & 0x3F) << 9)
            | (isCQ ? (1 << 21) : 0)
    }

    @inline(always)
    static func packRatioAux(syntax: UInt8, isCQ: Bool = false) -> UInt16 {
        UInt16(syntax & 0x07) | (isCQ ? (1 << 8) : 0)
    }

    static func addOuterParenWrap(_ op: inout WebCore.MQ.CompiledQueryOp, fnWrapper: UInt8 = 0) -> Bool {
        switch op.opcode {
        case CompiledQueryOpcode.not, CompiledQueryOpcode.and, CompiledQueryOpcode.or,
            CompiledQueryOpcode.rangeAnd, CompiledQueryOpcode.unknown:
            let wraps = op.aux & 0x3F
            let existingFn = (op.aux >> 6) & 0x03
            if fnWrapper != 0 {
                guard wraps == 0 && existingFn == 0 else { return false }
                op.aux = (op.aux & ~0xFF) | 1 | (UInt16(fnWrapper) << 6)
                return true
            }
            guard wraps < 31 else { return false }
            op.aux = (op.aux & ~0x3F) | (wraps + 1)
            return true
        case CompiledQueryOpcode.aspectRatio, CompiledQueryOpcode.deviceAspectRatio:
            let wraps = (op.aux >> 3) & 0x1F
            let existingFn = (op.aux >> 9) & 0x03
            if fnWrapper != 0 {
                guard wraps == 0 && existingFn == 0 else { return false }
                op.aux = (op.aux & ~(0x1F << 3 | 0x03 << 9)) | (1 << 3) | (UInt16(fnWrapper) << 9)
                return true
            }
            guard wraps < 31 else { return false }
            op.aux = (op.aux & ~(0x1F << 3)) | ((wraps + 1) << 3)
            return true
        case CompiledQueryOpcode.styleCustomProperty:
            let wraps = op.cmpAndUnit >> 2
            if fnWrapper == 1 {
                guard wraps == 0 && (op.cmpAndUnit & 2) == 0 else { return false }
                op.cmpAndUnit |= 2
                return true
            }
            guard fnWrapper == 0, wraps < 63 else { return false }
            op.cmpAndUnit = (op.cmpAndUnit & 0x03) | ((wraps + 1) << 2)
            return true
        default:
            let wraps = (op.reserved >> 15) & 0x3F
            let existingFn = (op.reserved >> 22) & 0x03
            if fnWrapper != 0 {
                guard wraps == 0 && existingFn == 0 else { return false }
                op.reserved = (op.reserved & ~(0x3F << 15 | 0x03 << 22)) | (1 << 15) | (UInt32(fnWrapper) << 22)
                return true
            }
            guard wraps < 63 else { return false }
            op.reserved = (op.reserved & ~(0x3F << 15)) | ((wraps + 1) << 15)
            return true
        }
    }
}

@inline(always)
func compiledQueryKleeneNot(_ val: UInt8) -> UInt8 {
    val == 2 ? 2 : (1 &- val)
}

@inline(always)
func compiledQueryKleeneAnd(_ lhs: UInt8, _ rhs: UInt8) -> UInt8 {
    if lhs == 0 || rhs == 0 { return 0 }
    if lhs == 1 && rhs == 1 { return 1 }
    return 2
}

@inline(always)
func compiledQueryKleeneOr(_ lhs: UInt8, _ rhs: UInt8) -> UInt8 {
    if lhs == 1 || rhs == 1 { return 1 }
    if lhs == 0 && rhs == 0 { return 0 }
    return 2
}

@inline(always)
func compiledQueryKleeneRangeAnd(_ lhs: UInt8, _ rhs: UInt8) -> UInt8 {
    if lhs == 2 || rhs == 2 { return 2 }
    return (lhs == 1 && rhs == 1) ? 1 : 0
}

@inline(always)
func compiledQueryCompare<T: Comparable>(_ cmp: UInt8, _ lhs: T, _ rhs: T) -> UInt8 {
    let matched: Bool
    switch cmp {
    case CompiledQueryOpcode.cmpLessThan: matched = lhs < rhs
    case CompiledQueryOpcode.cmpLessThanOrEqual: matched = lhs <= rhs
    case CompiledQueryOpcode.cmpEqual: matched = lhs == rhs
    case CompiledQueryOpcode.cmpGreaterThan: matched = lhs > rhs
    case CompiledQueryOpcode.cmpGreaterThanOrEqual: matched = lhs >= rhs
    default: matched = false
    }
    return matched ? 1 : 0
}

@inline(always)
func compiledQueryEvalIdent(_ cmp: UInt8, _ expectedId: UInt16, _ currentId: UInt16) -> UInt8 {
    if cmp == CompiledQueryOpcode.cmpBoolean {
        let isTruthy =
            currentId != WebCore.CSSValueID.None.rawValue
            && currentId != WebCore.CSSValueID.NoPreference.rawValue
        return isTruthy ? 1 : 0
    }
    return (expectedId == currentId) ? 1 : 0
}

@inline(always)
func compiledQueryEvalIdentPair(
    _ cmp: UInt8,
    _ expectedId: UInt16,
    _ id0: UInt16,
    _ id1: UInt16 = 0
) -> UInt8 {
    if id0 != 0 && compiledQueryEvalIdent(cmp, expectedId, id0) == 1 {
        return 1
    }
    if id1 != 0 && compiledQueryEvalIdent(cmp, expectedId, id1) == 1 {
        return 1
    }
    return 0
}

struct CompiledQueryOpBuffer {
    static let maxRPNStackDepth = 16

    var op0 = WebCore.MQ.CompiledQueryOp()
    var op1 = WebCore.MQ.CompiledQueryOp()
    var op2 = WebCore.MQ.CompiledQueryOp()
    var op3 = WebCore.MQ.CompiledQueryOp()
    var op4 = WebCore.MQ.CompiledQueryOp()
    var op5 = WebCore.MQ.CompiledQueryOp()
    var op6 = WebCore.MQ.CompiledQueryOp()
    var op7 = WebCore.MQ.CompiledQueryOp()
    var overflow: [WebCore.MQ.CompiledQueryOp] = []
    var count: Int = 0
    var stackDepth: Int = 0
    var maxStackDepth: Int = 0
    var canLazyFormat: Bool = true

    mutating func appendRawData(_ op: WebCore.MQ.CompiledQueryOp) -> Bool {
        appendRaw(op)
        return true
    }

    mutating func updateLastOp(_ transform: (inout WebCore.MQ.CompiledQueryOp) -> Bool) -> Bool {
        guard count > 0 else { return false }
        let idx = count - 1
        switch idx {
        case 0: return transform(&op0)
        case 1: return transform(&op1)
        case 2: return transform(&op2)
        case 3: return transform(&op3)
        case 4: return transform(&op4)
        case 5: return transform(&op5)
        case 6: return transform(&op6)
        case 7: return transform(&op7)
        default: return transform(&overflow[idx - 8])
        }
    }

    mutating func appendLeaf(_ op: WebCore.MQ.CompiledQueryOp) -> Bool {
        stackDepth += 1
        if stackDepth > Self.maxRPNStackDepth {
            return false
        }
        if stackDepth > maxStackDepth {
            maxStackDepth = stackDepth
        }
        appendRaw(op)
        return true
    }

    mutating func appendUnary(_ opcode: UInt8) -> Bool {
        guard stackDepth >= 1 else { return false }
        appendRaw(WebCore.MQ.CompiledQueryOp(opcode: opcode, cmpAndUnit: 0, aux: 0, reserved: 0, value: 0))
        return true
    }

    mutating func appendBinary(_ opcode: UInt8) -> Bool {
        guard stackDepth >= 2 else { return false }
        stackDepth -= 1
        appendRaw(WebCore.MQ.CompiledQueryOp(opcode: opcode, cmpAndUnit: 0, aux: 0, reserved: 0, value: 0))
        return true
    }

    private mutating func appendRaw(_ op: WebCore.MQ.CompiledQueryOp) {
        switch count {
        case 0: op0 = op
        case 1: op1 = op
        case 2: op2 = op
        case 3: op3 = op
        case 4: op4 = op
        case 5: op5 = op
        case 6: op6 = op
        case 7: op7 = op
        default:
            if overflow.isEmpty {
                overflow.reserveCapacity(16)
            }
            overflow.append(op)
        }
        count += 1
    }

    func emit(to output: inout WebCore.CSSStringBuilderFacade) {
        if count > 0 { output.appendCompiledOp(op0) }
        if count > 1 { output.appendCompiledOp(op1) }
        if count > 2 { output.appendCompiledOp(op2) }
        if count > 3 { output.appendCompiledOp(op3) }
        if count > 4 { output.appendCompiledOp(op4) }
        if count > 5 { output.appendCompiledOp(op5) }
        if count > 6 { output.appendCompiledOp(op6) }
        if count > 7 { output.appendCompiledOp(op7) }
        for extra in overflow {
            output.appendCompiledOp(extra)
        }
    }
}

private final class CompiledMQEntry: Sendable {
    let condition: GenericMQCondition
    let text: Swift.String
    let envMask: UInt16

    init(condition: GenericMQCondition, text: Swift.String, envMask: UInt16) {
        self.condition = condition
        self.text = text
        self.envMask = envMask
    }
}

@inline(always)
private func mqFastHash(_ text: Swift.String) -> UInt32 {
    let span = text.utf8Span.span
    var hash: UInt32 = 2_166_136_261
    for i in span.indices {
        hash = (hash ^ UInt32(span[i])) &* 16_777_619
    }
    return hash != 0 ? hash : 1
}

private struct CompiledMQSlot: Sendable {
    var hint: UInt32 = 0
    var textHash: UInt32 = 0
    var contextFlags: UInt8 = 0
    var entry: CompiledMQEntry?
}

private struct CompiledMQRegistry: Sendable {
    static let numSets = 1024
    static let ways = 4
    static let capacity = numSets * ways
    static let setMask: UInt32 = 1023
    static let slotMask: UInt32 = 4095
    static let validHintBit: UInt32 = 1 << 28
    static let maxTextUTF8Length = 512

    var slots: [CompiledMQSlot] = []
    var epochSeed: UInt32 = 1
    var evictHand: UInt8 = 0

    @inline(always)
    func lookupByHint(_ hint: UInt32, contextFlags: UInt8) -> CompiledMQEntry? {
        guard (hint & Self.validHintBit) != 0, slots.count == Self.capacity else {
            return nil
        }
        let slot = slots[Int(hint & Self.slotMask)]
        guard slot.hint == hint, slot.contextFlags == contextFlags else {
            return nil
        }
        return slot.entry
    }

    func lookupByText(
        textHash: UInt32,
        contextFlags: UInt8,
        text: Swift.String
    ) -> CompiledMQEntry? {
        guard textHash != 0, slots.count == Self.capacity else {
            return nil
        }
        let setBase = Int((textHash ^ (textHash >> 12) ^ UInt32(contextFlags)) & Self.setMask) << 2
        for way in 0..<Self.ways {
            let slot = slots[setBase + way]
            if slot.textHash == textHash, slot.contextFlags == contextFlags,
                let entry = slot.entry, entry.text == text
            {
                return entry
            }
        }
        return nil
    }

    mutating func store(
        textHash: UInt32,
        contextFlags: UInt8,
        entry: CompiledMQEntry
    ) -> UInt32 {
        let utf8Len = entry.text.utf8Span.span.count
        guard utf8Len > 0, utf8Len <= Self.maxTextUTF8Length else {
            return 0
        }
        if slots.isEmpty {
            slots = Array(repeating: CompiledMQSlot(), count: Self.capacity)
        }
        let setBase = Int((textHash ^ (textHash >> 12) ^ UInt32(contextFlags)) & Self.setMask) << 2
        var targetWay = -1
        for way in 0..<Self.ways {
            let slot = slots[setBase + way]
            if slot.textHash == textHash, slot.contextFlags == contextFlags,
                let existing = slot.entry, existing.text == entry.text
            {
                return slot.hint
            }
            if targetWay < 0 && slot.entry == nil {
                targetWay = way
            }
        }
        if targetWay < 0 {
            targetWay = Int(evictHand & 3)
            evictHand &+= 1
        }
        let slotIndex = setBase + targetWay
        let prevGen = (slots[slotIndex].hint >> 12) & 0xFFFF
        let gen: UInt32
        if prevGen == 0 {
            gen = epochSeed
        } else {
            gen = (prevGen == 0xFFFF) ? 1 : (prevGen &+ 1)
        }
        let hint = Self.validHintBit | (gen << 12) | UInt32(slotIndex)
        slots[slotIndex] = CompiledMQSlot(
            hint: hint,
            textHash: textHash,
            contextFlags: contextFlags,
            entry: entry
        )
        return hint
    }

    mutating func clear() {
        slots = []
        epochSeed = (epochSeed >= 0xFFFF) ? 1 : (epochSeed &+ 1)
    }
}

private let compiledMQRegistry = Mutex(CompiledMQRegistry())

func clearCompiledMQRegistry() {
    compiledMQRegistry.withLock {
        $0.clear()
    }
}

@inline(always)
private func lookupCompiledMQByHint(
    _ hint: UInt32,
    contextFlags: UInt8
) -> CompiledMQEntry? {
    compiledMQRegistry.withLock {
        $0.lookupByHint(hint, contextFlags: contextFlags)
    }
}

private func lookupCompiledMQCondition(
    _ condStr: Swift.String,
    contextFlags: UInt8
) -> CompiledMQEntry? {
    let utf8Len = condStr.utf8Span.span.count
    guard utf8Len > 0, utf8Len <= CompiledMQRegistry.maxTextUTF8Length else {
        return nil
    }
    let hash = mqFastHash(condStr)
    return compiledMQRegistry.withLock {
        $0.lookupByText(textHash: hash, contextFlags: contextFlags, text: condStr)
    }
}

@discardableResult
private func storeCompiledMQCondition(
    contextFlags: UInt8,
    entry: CompiledMQEntry
) -> UInt32 {
    let utf8Len = entry.text.utf8Span.span.count
    guard utf8Len > 0, utf8Len <= CompiledMQRegistry.maxTextUTF8Length else {
        return 0
    }
    let hash = mqFastHash(entry.text)
    return compiledMQRegistry.withLock {
        $0.store(textHash: hash, contextFlags: contextFlags, entry: entry)
    }
}

private func classifyMQLengthUnit(_ unit: GenericMQLengthUnit, into mask: inout UInt16) {
    switch unit {
    case .px, .cm, .mm, .q, .inch, .pt, .pc:
        break
    case .em:
        mask |= mqEnvNeedsElemFont
    case .rem:
        mask |= mqEnvNeedsRootFont
    case .vw:
        mask |= mqEnvNeedsWidth
    case .vh:
        mask |= mqEnvNeedsHeight
    case .vmin, .vmax:
        mask |= mqEnvNeedsWidth | mqEnvNeedsHeight
    case .ex, .rex, .cap, .rcap, .ch, .rch, .ic, .ric, .lh, .rlh:
        mask |= mqEnvNeedsFontMetrics | mqEnvNeedsElemFont | mqEnvNeedsRootFont
    case .vi, .vb, .svw, .svh, .svmin, .svmax, .svi, .svb, .lvw, .lvh, .lvmin, .lvmax, .lvi, .lvb,
        .dvw, .dvh, .dvmin, .dvmax, .dvi, .dvb, .cqw, .cqh, .cqi, .cqb, .cqmin, .cqmax:
        mask |= mqEnvNeedsViewportVariants | mqEnvNeedsWidth | mqEnvNeedsHeight
    }
}

private func classifyMQCalcUnits(_ expr: GenericMQCalcExpr, into mask: inout UInt16) {
    switch expr {
    case .length(_, let unit):
        classifyMQLengthUnit(unit, into: &mask)
    case .env(_, let fallback):
        if let fallback {
            classifyMQCalcUnits(fallback, into: &mask)
        }
    case .negate(let sub), .invert(let sub), .sign(let sub), .abs(let sub, _):
        classifyMQCalcUnits(sub, into: &mask)
    case .sum(let items), .product(let items), .min(let items, _), .max(let items, _):
        for item in items {
            classifyMQCalcUnits(item, into: &mask)
        }
    case .clamp(let lo, let val, let hi, _):
        if let lo { classifyMQCalcUnits(lo, into: &mask) }
        classifyMQCalcUnits(val, into: &mask)
        if let hi { classifyMQCalcUnits(hi, into: &mask) }
    case .number, .resolution, .percentage:
        break
    }
}

private func classifyMQValueUnits(_ value: GenericMQValue?, into mask: inout UInt16) {
    guard let value else { return }
    switch value {
    case .length(_, let unit):
        classifyMQLengthUnit(unit, into: &mask)
    case .lengthCalc(let expr), .resolutionCalc(let expr):
        classifyMQCalcUnits(expr, into: &mask)
    case .integer(.calc(let expr)), .number(.calc(let expr)):
        classifyMQCalcUnits(expr, into: &mask)
    case .ratio(let num, let den):
        if case .calc(let e1) = num { classifyMQCalcUnits(e1, into: &mask) }
        if case .calc(let e2) = den { classifyMQCalcUnits(e2, into: &mask) }
    default:
        break
    }
}

private func classifyMQFeatureEnv(_ feat: GenericMQFeature, into mask: inout UInt16) {
    let deps = MediaQueryFeaturesTable.dynamicDependencies(for: feat.featureId)
    mask |= UInt16(deps.rawValue & 0x07)
    classifyMQValueUnits(feat.leftComparison?.value, into: &mask)
    classifyMQValueUnits(feat.rightComparison?.value, into: &mask)
    switch feat.featureId {
    case .width:
        mask |= mqEnvNeedsWidth
    case .height:
        mask |= mqEnvNeedsHeight
    case .orientation, .aspectRatio:
        mask |= mqEnvNeedsWidth | mqEnvNeedsHeight
    case .prefersColorScheme:
        mask |= mqEnvNeedsDarkAppearance
    case .hover, .anyHover, .pointer, .anyPointer:
        mask |= mqEnvNeedsHoverPointer
    case .resolution, .devicePixelRatio:
        mask |= mqEnvNeedsViewMediaType | mqEnvNeedsScaleFactor
    case .overflowBlock, .update:
        mask |= mqEnvNeedsViewMediaType
    case .deviceWidth, .deviceHeight, .deviceAspectRatio:
        mask |= mqEnvNeedsScreenRect
    case .overflowInline, .forcedColors, .grid, .scan, .colorIndex, .animation, .transform2d,
        .transition, .prefersDarkInterface:
        break
    case .none, .prefersReducedMotion, .prefersContrast, .color, .colorGamut, .displayMode,
        .dynamicRange, .invertedColors, .monochrome, .scripting, .transform3d, .videoPlayableInline,
        .devicePosture, .horizontalViewportSegments, .verticalViewportSegments:
        mask |= mqEnvNeedsExtended
    }
}

private func classifyMQNodeEnv(_ node: GenericMQNode, into mask: inout UInt16) {
    switch node {
    case .condition(let cond):
        for child in cond.queries {
            classifyMQNodeEnv(child, into: &mask)
        }
    case .feature(let feat):
        classifyMQFeatureEnv(feat, into: &mask)
    case .generalEnclosed:
        break
    }
}

private func computeMQConditionEnvMask(_ condition: GenericMQCondition) -> UInt16 {
    var deps: GenericMQDynamicDeps = []
    MediaQueryEvaluatorEngine.collectNodeDependencies(.condition(condition), into: &deps)
    var mask = UInt16(deps.rawValue & 0x07)
    classifyMQNodeEnv(.condition(condition), into: &mask)
    return mask
}

private func mqOpcodeForFeatureId(_ fid: GenericMQFeatureId) -> UInt8? {
    switch fid {
    case .none: return nil
    case .width: return CompiledQueryOpcode.width
    case .height: return CompiledQueryOpcode.height
    case .orientation: return CompiledQueryOpcode.orientation
    case .aspectRatio: return CompiledQueryOpcode.aspectRatio
    case .resolution: return CompiledQueryOpcode.resolution
    case .prefersColorScheme: return CompiledQueryOpcode.prefersColorScheme
    case .hover: return CompiledQueryOpcode.hover
    case .anyHover: return CompiledQueryOpcode.anyHover
    case .pointer: return CompiledQueryOpcode.pointer
    case .anyPointer: return CompiledQueryOpcode.anyPointer
    case .prefersReducedMotion: return CompiledQueryOpcode.prefersReducedMotion
    case .prefersContrast: return CompiledQueryOpcode.prefersContrast
    case .scripting: return CompiledQueryOpcode.scripting
    case .update: return CompiledQueryOpcode.update
    case .color: return CompiledQueryOpcode.color
    case .monochrome: return CompiledQueryOpcode.monochrome
    case .colorGamut: return CompiledQueryOpcode.colorGamut
    case .dynamicRange: return CompiledQueryOpcode.dynamicRange
    case .overflowBlock: return CompiledQueryOpcode.overflowBlock
    case .overflowInline: return CompiledQueryOpcode.overflowInline
    case .displayMode: return CompiledQueryOpcode.displayMode
    case .invertedColors: return CompiledQueryOpcode.invertedColors
    case .grid: return CompiledQueryOpcode.grid
    case .scan: return CompiledQueryOpcode.scan
    case .forcedColors: return CompiledQueryOpcode.forcedColors
    case .colorIndex: return CompiledQueryOpcode.colorIndex
    case .prefersDarkInterface: return CompiledQueryOpcode.prefersDarkInterface
    case .deviceWidth: return CompiledQueryOpcode.deviceWidth
    case .deviceHeight: return CompiledQueryOpcode.deviceHeight
    case .deviceAspectRatio: return CompiledQueryOpcode.deviceAspectRatio
    case .devicePixelRatio: return CompiledQueryOpcode.devicePixelRatio
    case .animation, .transform2d, .transition: return CompiledQueryOpcode.animation
    case .transform3d: return CompiledQueryOpcode.transform3d
    case .videoPlayableInline: return CompiledQueryOpcode.videoPlayableInline
    case .devicePosture: return CompiledQueryOpcode.devicePosture
    case .horizontalViewportSegments: return CompiledQueryOpcode.horizontalViewportSegments
    case .verticalViewportSegments: return CompiledQueryOpcode.verticalViewportSegments
    }
}

struct EncodedRPNValue {
    var unit: UInt8
    var aux: UInt16
    var reserved: UInt32
    var scalar: Double
    var origUnit: UInt8
}

private func encodeMQValueForRPN(_ value: GenericMQValue) -> EncodedRPNValue? {
    switch value {
    case .keyword(let valueId):
        return EncodedRPNValue(
            unit: CompiledQueryOpcode.unitIdent,
            aux: valueId,
            reserved: 0,
            scalar: 0.0,
            origUnit: CompiledQueryFormatMeta.origUnitIdent
        )
    case .length(let v, let lenUnit):
        if let fixedFactor = lenUnit.canonicalPixelsFactor {
            let orig = (lenUnit == .px) ? CompiledQueryFormatMeta.origUnitPx : CompiledQueryFormatMeta.origUnitLossy
            return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v * fixedFactor, origUnit: orig)
        }
        switch lenUnit {
        case .em: return EncodedRPNValue(unit: CompiledQueryOpcode.unitEm, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitEm)
        case .rem: return EncodedRPNValue(unit: CompiledQueryOpcode.unitRem, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitRem)
        case .vw: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVw, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVw)
        case .vh: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVh, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVh)
        case .vmin: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVmin, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVmin)
        case .vmax: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVmax, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVmax)
        default: return nil
        }
    case .resolution(let v, let resUnit):
        let orig: UInt8
        switch resUnit {
        case .dppx: orig = CompiledQueryFormatMeta.origUnitDppx
        case .x: orig = CompiledQueryFormatMeta.origUnitX
        case .dpi, .dpcm: orig = CompiledQueryFormatMeta.origUnitLossy
        }
        return EncodedRPNValue(unit: CompiledQueryOpcode.unitDppx, aux: 0, reserved: 0, scalar: v * resUnit.dppxFactor, origUnit: orig)
    case .integer(let atom):
        guard case .raw(let rawVal) = atom, !rawVal.isNaN else { return nil }
        let rounded = rawVal.rounded(.toNearestOrAwayFromZero)
        let clamped: Double
        if rounded >= Double(Int32.max) {
            clamped = Double(Int32.max)
        } else if rounded <= Double(Int32.min) {
            clamped = Double(Int32.min)
        } else {
            clamped = Double(Int32(rounded))
        }
        let orig = (clamped == rawVal) ? CompiledQueryFormatMeta.origUnitNumber : CompiledQueryFormatMeta.origUnitLossy
        return EncodedRPNValue(unit: CompiledQueryOpcode.unitInteger, aux: 0, reserved: 0, scalar: clamped, origUnit: orig)
    case .number(let atom):
        guard case .raw(let rawVal) = atom, !rawVal.isNaN else { return nil }
        let auxVal: UInt16 = (rawVal == 0.0) ? 1 : 0
        return EncodedRPNValue(
            unit: CompiledQueryOpcode.unitNumber,
            aux: auxVal,
            reserved: 0,
            scalar: rawVal == 0.0 ? 0.0 : rawVal,
            origUnit: CompiledQueryFormatMeta.origUnitNumber
        )
    case .ratio(let numAtom, let denAtom):
        guard case .raw(let num) = numAtom, case .raw(let den) = denAtom,
            !num.isNaN, !den.isNaN,
            den >= 0.0, den <= Double(UInt32.max)
        else {
            return nil
        }
        let denU32 = UInt32(den)
        guard Double(denU32) == den else { return nil }
        return EncodedRPNValue(unit: CompiledQueryOpcode.unitRatio, aux: 0, reserved: denU32, scalar: num, origUnit: CompiledQueryFormatMeta.origUnitNumber)
    case .lengthCalc, .resolutionCalc:
        return nil
    }
}

private func normalizeMQRPNUnitForFeature(
    featureId: GenericMQFeatureId,
    encoded: EncodedRPNValue
) -> EncodedRPNValue? {
    switch featureId {
    case .width, .height, .deviceWidth, .deviceHeight:
        if (encoded.unit == CompiledQueryOpcode.unitInteger && encoded.scalar == 0.0)
            || (encoded.unit == CompiledQueryOpcode.unitNumber && encoded.aux == 1)
        {
            return EncodedRPNValue(
                unit: CompiledQueryOpcode.unitPx,
                aux: 0,
                reserved: 0,
                scalar: 0.0,
                origUnit: encoded.origUnit
            )
        }
        switch encoded.unit {
        case CompiledQueryOpcode.unitPx, CompiledQueryOpcode.unitEm, CompiledQueryOpcode.unitRem,
            CompiledQueryOpcode.unitVw, CompiledQueryOpcode.unitVh,
            CompiledQueryOpcode.unitVmin, CompiledQueryOpcode.unitVmax:
            return encoded
        default:
            return nil
        }
    case .devicePixelRatio:
        if encoded.unit == CompiledQueryOpcode.unitInteger || encoded.unit == CompiledQueryOpcode.unitNumber {
            return EncodedRPNValue(
                unit: CompiledQueryOpcode.unitNumber,
                aux: 0,
                reserved: 0,
                scalar: encoded.scalar,
                origUnit: encoded.origUnit
            )
        }
        return nil
    case .color, .monochrome, .colorIndex, .horizontalViewportSegments, .verticalViewportSegments,
        .grid, .animation, .transform2d, .transform3d, .transition, .videoPlayableInline:
        if encoded.unit == CompiledQueryOpcode.unitInteger {
            return encoded
        }
        if encoded.unit == CompiledQueryOpcode.unitNumber && encoded.scalar.rounded(.towardZero) == encoded.scalar {
            let clamped = max(Double(Int32.min), min(Double(Int32.max), encoded.scalar))
            let val = Double(Int32(clamped))
            let orig = (val == encoded.scalar) ? encoded.origUnit : CompiledQueryFormatMeta.origUnitLossy
            return EncodedRPNValue(unit: CompiledQueryOpcode.unitInteger, aux: 0, reserved: 0, scalar: val, origUnit: orig)
        }
        return nil
    case .aspectRatio, .deviceAspectRatio:
        return encoded.unit == CompiledQueryOpcode.unitRatio ? encoded : nil
    case .resolution:
        return encoded.unit == CompiledQueryOpcode.unitDppx ? encoded : nil
    default:
        return encoded.unit == CompiledQueryOpcode.unitIdent ? encoded : nil
    }
}

func makeCompiledLeafOp(
    opcode: UInt8,
    cmp: UInt8,
    featureCode: UInt8,
    syntax: UInt8,
    enc: EncodedRPNValue,
    isCQ: Bool,
    buf: inout CompiledQueryOpBuffer
) -> WebCore.MQ.CompiledQueryOp {
    if enc.origUnit == CompiledQueryFormatMeta.origUnitLossy {
        buf.canLazyFormat = false
    }
    let packed = CompiledQueryOpcode.packCmpAndUnit(cmp, enc.unit)
    if opcode == CompiledQueryOpcode.aspectRatio || opcode == CompiledQueryOpcode.deviceAspectRatio {
        return WebCore.MQ.CompiledQueryOp(
            opcode: opcode,
            cmpAndUnit: packed,
            aux: CompiledQueryFormatMeta.packRatioAux(syntax: syntax, isCQ: isCQ),
            reserved: enc.reserved,
            value: enc.scalar
        )
    }
    let meta = CompiledQueryFormatMeta.packLeafReserved(
        featureCode: featureCode,
        syntax: syntax,
        origUnit: enc.origUnit,
        isCQ: isCQ
    )
    return WebCore.MQ.CompiledQueryOp(
        opcode: opcode,
        cmpAndUnit: packed,
        aux: enc.aux,
        reserved: meta,
        value: enc.scalar
    )
}

private func compileMQFeatureToRPN(
    _ feat: GenericMQFeature,
    into buf: inout CompiledQueryOpBuffer
) -> Bool {
    guard let opcode = mqOpcodeForFeatureId(feat.featureId) else {
        return false
    }
    let featureCode = feat.featureId.rawValue
    let hasLeft = (feat.leftComparison != nil && feat.leftComparison?.op != GenericMQComparisonOp.none)
    let hasRight = (feat.rightComparison != nil && feat.rightComparison?.op != GenericMQComparisonOp.none)

    if !hasLeft && !hasRight {
        let boolEnc = EncodedRPNValue(
            unit: CompiledQueryOpcode.unitNone,
            aux: 0,
            reserved: 0,
            scalar: 0.0,
            origUnit: CompiledQueryFormatMeta.origUnitNone
        )
        return buf.appendLeaf(
            makeCompiledLeafOp(
                opcode: opcode,
                cmp: CompiledQueryOpcode.cmpBoolean,
                featureCode: featureCode,
                syntax: CompiledQueryFormatMeta.syntaxBoolean,
                enc: boolEnc,
                isCQ: false,
                buf: &buf
            )
        )
    }

    if hasLeft, let left = feat.leftComparison {
        guard
            let cmp = CompiledQueryOpcode.flipCmp(left.op),
            let rawEnc = encodeMQValueForRPN(left.value),
            let enc = normalizeMQRPNUnitForFeature(featureId: feat.featureId, encoded: rawEnc)
        else {
            return false
        }
        let syntax = hasRight ? CompiledQueryFormatMeta.syntaxRange3Left : CompiledQueryFormatMeta.syntaxRangeLeft
        guard
            buf.appendLeaf(
                makeCompiledLeafOp(
                    opcode: opcode,
                    cmp: cmp,
                    featureCode: featureCode,
                    syntax: syntax,
                    enc: enc,
                    isCQ: false,
                    buf: &buf
                )
            )
        else {
            return false
        }
    }

    if hasRight, let right = feat.rightComparison {
        guard
            let cmp = CompiledQueryOpcode.directCmp(right.op),
            let rawEnc = encodeMQValueForRPN(right.value),
            let enc = normalizeMQRPNUnitForFeature(featureId: feat.featureId, encoded: rawEnc)
        else {
            return false
        }
        let syntax: UInt8
        if feat.syntax == .plain {
            switch right.op {
            case .greaterThanOrEqual: syntax = CompiledQueryFormatMeta.syntaxPlainMin
            case .lessThanOrEqual: syntax = CompiledQueryFormatMeta.syntaxPlainMax
            default: syntax = CompiledQueryFormatMeta.syntaxPlainEqual
            }
        } else {
            syntax = hasLeft ? CompiledQueryFormatMeta.syntaxRange3Right : CompiledQueryFormatMeta.syntaxRangeRight
        }
        guard
            buf.appendLeaf(
                makeCompiledLeafOp(
                    opcode: opcode,
                    cmp: cmp,
                    featureCode: featureCode,
                    syntax: syntax,
                    enc: enc,
                    isCQ: false,
                    buf: &buf
                )
            )
        else {
            return false
        }
    }

    if hasLeft && hasRight {
        return buf.appendBinary(CompiledQueryOpcode.rangeAnd)
    }
    return true
}

private func encodeGeneralEnclosedAux(name: Swift.String, text: Swift.String) -> UInt16 {
    guard name.isEmpty else { return 0 }
    switch text {
    case "not print": return 1 << 8
    case "not screen": return 2 << 8
    case "not all": return 3 << 8
    case "print": return 4 << 8
    case "screen": return 5 << 8
    case "all": return 6 << 8
    case "only print": return 7 << 8
    case "only screen": return 8 << 8
    case "only all": return 9 << 8
    default: return 0
    }
}

private func compileMQNodeToRPN(
    _ node: GenericMQNode,
    into buf: inout CompiledQueryOpBuffer
) -> Bool {
    switch node {
    case .condition(let cond):
        guard compileMQConditionToRPN(cond, into: &buf) else { return false }
        return buf.updateLastOp { CompiledQueryFormatMeta.addOuterParenWrap(&$0) }
    case .feature(let feat):
        return compileMQFeatureToRPN(feat, into: &buf)
    case .generalEnclosed(let name, let text):
        let aux = encodeGeneralEnclosedAux(name: name, text: text)
        if aux == 0 {
            buf.canLazyFormat = false
        }
        return buf.appendLeaf(
            WebCore.MQ.CompiledQueryOp(opcode: CompiledQueryOpcode.unknown, cmpAndUnit: 0, aux: aux, reserved: 0, value: 0.0)
        )
    }
}

private func compileMQConditionToRPN(
    _ cond: GenericMQCondition,
    into buf: inout CompiledQueryOpBuffer
) -> Bool {
    guard !cond.queries.isEmpty else { return false }
    switch cond.logicalOp {
    case .not:
        guard cond.queries.count == 1, compileMQNodeToRPN(cond.queries[0], into: &buf) else {
            return false
        }
        return buf.appendUnary(CompiledQueryOpcode.not)
    case .and, .or:
        let combOp = (cond.logicalOp == .and) ? CompiledQueryOpcode.and : CompiledQueryOpcode.or
        for (idx, child) in cond.queries.enumerated() {
            guard compileMQNodeToRPN(child, into: &buf) else {
                return false
            }
            if idx > 0 {
                guard buf.appendBinary(combOp) else {
                    return false
                }
            }
        }
        return true
    }
}

struct QueryTokenCursor {
    static var tokIdent: UInt8 { UInt8(WebCore.IdentToken.rawValue) }
    static var tokFunction: UInt8 { UInt8(WebCore.FunctionToken.rawValue) }
    static var tokBadUrl: UInt8 { UInt8(WebCore.BadUrlToken.rawValue) }
    static var tokDelimiter: UInt8 { UInt8(WebCore.DelimiterToken.rawValue) }
    static var tokNumber: UInt8 { UInt8(WebCore.NumberToken.rawValue) }
    static var tokDimension: UInt8 { UInt8(WebCore.DimensionToken.rawValue) }
    static var tokColon: UInt8 { UInt8(WebCore.ColonToken.rawValue) }
    static var tokComma: UInt8 { UInt8(WebCore.CommaToken.rawValue) }
    static var tokLeftParen: UInt8 { UInt8(WebCore.LeftParenthesisToken.rawValue) }
    static var tokRightParen: UInt8 { UInt8(WebCore.RightParenthesisToken.rawValue) }
    static var tokRightBracket: UInt8 { UInt8(WebCore.RightBracketToken.rawValue) }
    static var tokRightBrace: UInt8 { UInt8(WebCore.RightBraceToken.rawValue) }
    static var tokBadString: UInt8 { UInt8(WebCore.BadStringToken.rawValue) }
    static var blockStart: UInt8 { UInt8(WebCore.CSSParserToken.BlockStart.rawValue) }
    static var blockEnd: UInt8 { UInt8(WebCore.CSSParserToken.BlockEnd.rawValue) }

    var index: Int
    var end: Int

    @inline(always)
    var atEnd: Bool { index >= end }

    @inline(always)
    static func isWhitespace(_ type: UInt8) -> Bool {
        type == UInt8(WebCore.NonNewlineWhitespaceToken.rawValue)
            || type == UInt8(WebCore.NewlineToken.rawValue)
    }

    @inline(always)
    mutating func consumeWhitespace(in reader: borrowing WebCore.CSSStringBuilderFacade) {
        while index < end && Self.isWhitespace(reader.type(index)) {
            index += 1
        }
    }

    @inline(always)
    mutating func trimTrailingWhitespace(in reader: borrowing WebCore.CSSStringBuilderFacade) {
        while end > index && Self.isWhitespace(reader.type(end - 1)) {
            end -= 1
        }
    }

    mutating func consumeBlock(in reader: borrowing WebCore.CSSStringBuilderFacade) -> QueryTokenCursor {
        let start = index + 1
        var nesting = 0
        repeat {
            let bt = reader.blockType(index)
            if bt == Self.blockStart {
                nesting += 1
            } else if bt == Self.blockEnd {
                nesting -= 1
            }
            index += 1
        } while nesting > 0 && index < end
        return QueryTokenCursor(index: start, end: nesting > 0 ? index : (index - 1))
    }

    mutating func consumeComponentValue(in reader: borrowing WebCore.CSSStringBuilderFacade) {
        var nesting = 0
        repeat {
            let bt = reader.blockType(index)
            if bt == Self.blockStart {
                nesting += 1
            } else if bt == Self.blockEnd {
                nesting -= 1
            }
            index += 1
        } while nesting > 0 && index < end
    }

    mutating func consumeAnyValue(in reader: borrowing WebCore.CSSStringBuilderFacade) -> Bool {
        while index < end {
            let t = reader.type(index)
            if t == Self.tokBadString || t == Self.tokBadUrl {
                return false
            }
            if (t == Self.tokRightParen || t == Self.tokRightBracket || t == Self.tokRightBrace)
                && reader.blockType(index) != Self.blockEnd
            {
                return false
            }
            index += 1
        }
        return true
    }

    @inline(always)
    static func readValueASCII(
        at idx: Int,
        in reader: borrowing WebCore.CSSStringBuilderFacade,
        into buf: inout InlineArray<32, UInt8>
    ) -> Int? {
        let len = Int(reader.valueLength(idx))
        guard len > 0, len <= 32 else { return nil }
        for i in 0..<len {
            let u = reader.valueCharacter(idx, UInt32(i))
            guard u < 0x80 else { return nil }
            buf[i] = UInt8(truncatingIfNeeded: u)
        }
        return len
    }

    @inline(always)
    static func readTextASCII(
        at idx: Int,
        in reader: borrowing WebCore.CSSStringBuilderFacade,
        into buf: inout InlineArray<32, UInt8>
    ) -> Int? {
        let rawLen = reader.textLength(idx)
        guard rawLen != UInt32.max else { return nil }
        let len = Int(rawLen)
        guard len > 0, len <= 32 else { return nil }
        for i in 0..<len {
            let u = reader.textCharacter(idx, UInt32(i))
            guard u < 0x80 else { return nil }
            buf[i] = UInt8(truncatingIfNeeded: u)
        }
        return len
    }

    @inline(always)
    func isIdent2(_ reader: borrowing WebCore.CSSStringBuilderFacade, _ b0: UInt8, _ b1: UInt8) -> Bool {
        index < end && reader.type(index) == Self.tokIdent && reader.valueLength(index) == 2
            && (reader.valueCharacter(index, 0) | 0x20) == UInt16(b0)
            && (reader.valueCharacter(index, 1) | 0x20) == UInt16(b1)
    }

    @inline(always)
    func isIdent3(_ reader: borrowing WebCore.CSSStringBuilderFacade, _ b0: UInt8, _ b1: UInt8, _ b2: UInt8) -> Bool {
        index < end && reader.type(index) == Self.tokIdent && reader.valueLength(index) == 3
            && (reader.valueCharacter(index, 0) | 0x20) == UInt16(b0)
            && (reader.valueCharacter(index, 1) | 0x20) == UInt16(b1)
            && (reader.valueCharacter(index, 2) | 0x20) == UInt16(b2)
    }

    @inline(always)
    func isIdent4(_ reader: borrowing WebCore.CSSStringBuilderFacade, _ b0: UInt8, _ b1: UInt8, _ b2: UInt8, _ b3: UInt8) -> Bool {
        index < end && reader.type(index) == Self.tokIdent && reader.valueLength(index) == 4
            && (reader.valueCharacter(index, 0) | 0x20) == UInt16(b0)
            && (reader.valueCharacter(index, 1) | 0x20) == UInt16(b1)
            && (reader.valueCharacter(index, 2) | 0x20) == UInt16(b2)
            && (reader.valueCharacter(index, 3) | 0x20) == UInt16(b3)
    }

    mutating func consumeRangeOp(in reader: borrowing WebCore.CSSStringBuilderFacade) -> GenericMQComparisonOp? {
        guard index < end, reader.type(index) == Self.tokDelimiter else { return nil }
        let d0 = reader.delimiter(index)
        index += 1
        guard !atEnd else { return nil }
        switch d0 {
        case 0x3D:
            consumeWhitespace(in: reader)
            return .equal
        case 0x3C:
            if reader.type(index) == Self.tokDelimiter && reader.delimiter(index) == 0x3D {
                index += 1
                consumeWhitespace(in: reader)
                return .lessThanOrEqual
            }
            consumeWhitespace(in: reader)
            return .lessThan
        case 0x3E:
            if reader.type(index) == Self.tokDelimiter && reader.delimiter(index) == 0x3D {
                index += 1
                consumeWhitespace(in: reader)
                return .greaterThanOrEqual
            }
            consumeWhitespace(in: reader)
            return .greaterThan
        default:
            return nil
        }
    }

    func lookupMQFeature(
        allowMinMaxPrefix: Bool,
        context: GenericMQParserContext,
        in reader: borrowing WebCore.CSSStringBuilderFacade
    ) -> (schema: GenericMQFeatureSchema, op: GenericMQComparisonOp)? {
        guard index < end, reader.type(index) == Self.tokIdent else { return nil }
        var asciiBuf = InlineArray<32, UInt8>(repeating: 0)
        guard let len = Self.readValueASCII(at: index, in: reader, into: &asciiBuf) else { return nil }
        return MediaQueryFeaturesTable.lookupUTF8(
            asciiBuf.span,
            start: 0,
            end: len,
            allowMinMaxPrefix: allowMinMaxPrefix,
            context: context
        )
    }
}

enum FastQueryParseResult<T> {
    case ok(T)
    case failed
    case fallback
}

private func consumeFastMQValue(
    _ cursor: inout QueryTokenCursor,
    in reader: borrowing WebCore.CSSStringBuilderFacade
) -> FastQueryParseResult<GenericMQValue> {
    guard !cursor.atEnd else { return .failed }
    let t = reader.type(cursor.index)
    if t == QueryTokenCursor.tokFunction {
        return .fallback
    }
    if t == QueryTokenCursor.tokIdent {
        var asciiBuf = InlineArray<32, UInt8>(repeating: 0)
        guard
            let len = QueryTokenCursor.readValueASCII(at: cursor.index, in: reader, into: &asciiBuf),
            let kwId = MediaQueryKeywordTable.keywordIdFromUTF8(asciiBuf.span, start: 0, end: len)
        else {
            return .failed
        }
        cursor.index += 1
        cursor.consumeWhitespace(in: reader)
        return .ok(.keyword(valueId: kwId))
    }
    if t == QueryTokenCursor.tokNumber {
        let numVal = reader.numericValue(cursor.index)
        if numVal >= 0 {
            var probe = cursor
            probe.index += 1
            probe.consumeWhitespace(in: reader)
            if !probe.atEnd && reader.type(probe.index) == QueryTokenCursor.tokDelimiter
                && reader.delimiter(probe.index) == 0x2F
            {
                probe.index += 1
                probe.consumeWhitespace(in: reader)
                if !probe.atEnd && reader.type(probe.index) == QueryTokenCursor.tokFunction {
                    return .fallback
                }
                if !probe.atEnd && reader.type(probe.index) == QueryTokenCursor.tokNumber {
                    let denVal = reader.numericValue(probe.index)
                    if denVal >= 0 {
                        probe.index += 1
                        probe.consumeWhitespace(in: reader)
                        cursor = probe
                        return .ok(.ratio(numerator: .raw(numVal), denominator: .raw(denVal)))
                    }
                }
            }
        }
        let isInt = reader.isIntegerNumber(cursor.index)
        cursor.index += 1
        cursor.consumeWhitespace(in: reader)
        return .ok(isInt ? .integer(.raw(numVal)) : .number(.raw(numVal)))
    }
    if t == QueryTokenCursor.tokDimension {
        var asciiBuf = InlineArray<32, UInt8>(repeating: 0)
        guard let len = QueryTokenCursor.readValueASCII(at: cursor.index, in: reader, into: &asciiBuf) else {
            return .failed
        }
        let numVal = reader.numericValue(cursor.index)
        if let lenUnit = GenericMQLengthUnit.fromUTF8(asciiBuf.span, start: 0, end: len) {
            cursor.index += 1
            cursor.consumeWhitespace(in: reader)
            return .ok(.length(numVal, lenUnit))
        }
        if let resUnit = GenericMQResolutionUnit.fromUTF8(asciiBuf.span, start: 0, end: len) {
            guard numVal >= 0 else { return .failed }
            cursor.index += 1
            cursor.consumeWhitespace(in: reader)
            return .ok(.resolution(numVal, resUnit))
        }
    }
    return .failed
}

private func consumeFastMQFeature(
    _ cursor: inout QueryTokenCursor,
    context: GenericMQParserContext,
    in reader: borrowing WebCore.CSSStringBuilderFacade
) -> FastQueryParseResult<GenericMQFeature> {
    var plainRange = cursor
    if let resolved = plainRange.lookupMQFeature(allowMinMaxPrefix: true, context: context, in: reader) {
        plainRange.index += 1
        plainRange.consumeWhitespace(in: reader)
        if plainRange.atEnd {
            if resolved.op == .equal {
                cursor = plainRange
                return .ok(GenericMQFeature(featureId: resolved.schema.featureId, syntax: .boolean))
            }
        } else if reader.type(plainRange.index) == QueryTokenCursor.tokColon {
            plainRange.index += 1
            plainRange.consumeWhitespace(in: reader)
            switch consumeFastMQValue(&plainRange, in: reader) {
            case .fallback:
                return .fallback
            case .ok(var val):
                if plainRange.atEnd
                    && (resolved.schema.type != .discrete || resolved.op == .equal)
                    && GenericMQFeatureParser.validateValueAgainstSchema(&val, schema: resolved.schema)
                {
                    cursor = plainRange
                    return .ok(
                        GenericMQFeature(
                            featureId: resolved.schema.featureId,
                            syntax: .plain,
                            rightComparison: GenericMQComparison(op: resolved.op, value: val)
                        )
                    )
                }
            case .failed:
                break
            }
        }
    }

    var r = cursor
    if !r.atEnd && reader.type(r.index) == QueryTokenCursor.tokFunction {
        return .fallback
    }
    var leftComp: GenericMQComparison?
    if !r.atEnd && reader.type(r.index) != QueryTokenCursor.tokIdent {
        switch consumeFastMQValue(&r, in: reader) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok(let lVal):
            guard let lOp = r.consumeRangeOp(in: reader) else { return .failed }
            leftComp = GenericMQComparison(op: lOp, value: lVal)
        }
    }
    guard
        let resolved = r.lookupMQFeature(allowMinMaxPrefix: false, context: context, in: reader),
        resolved.schema.type == .range
    else {
        return .failed
    }
    r.index += 1
    r.consumeWhitespace(in: reader)
    var rightComp: GenericMQComparison?
    if !r.atEnd {
        guard let rOp = r.consumeRangeOp(in: reader) else { return .failed }
        switch consumeFastMQValue(&r, in: reader) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok(let rVal): rightComp = GenericMQComparison(op: rOp, value: rVal)
        }
    }
    guard r.atEnd, leftComp != nil || rightComp != nil else { return .failed }
    if let l = leftComp, let rt = rightComp, !GenericMQComparisonOp.isConsistentThreeWay(l.op, rt.op) {
        return .failed
    }
    if var l = leftComp {
        guard GenericMQFeatureParser.validateValueAgainstSchema(&l.value, schema: resolved.schema) else { return .failed }
        leftComp = l
    }
    if var rt = rightComp {
        guard GenericMQFeatureParser.validateValueAgainstSchema(&rt.value, schema: resolved.schema) else { return .failed }
        rightComp = rt
    }
    cursor = r
    return .ok(GenericMQFeature(featureId: resolved.schema.featureId, syntax: .range, leftComparison: leftComp, rightComparison: rightComp))
}

private func consumeFastMQQueryInParens(
    _ cursor: inout QueryTokenCursor,
    context: GenericMQParserContext,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    buf: inout CompiledQueryOpBuffer,
    envMask: inout UInt16
) -> FastQueryParseResult<Void> {
    guard !cursor.atEnd else { return .failed }
    let t = reader.type(cursor.index)
    if t == QueryTokenCursor.tokFunction {
        return .fallback
    }
    guard t == QueryTokenCursor.tokLeftParen else {
        return .failed
    }
    let origBlock = cursor.consumeBlock(in: reader)
    cursor.consumeWhitespace(in: reader)

    var block = origBlock
    block.consumeWhitespace(in: reader)

    var featCursor = block
    switch consumeFastMQFeature(&featCursor, context: context, in: reader) {
    case .fallback:
        return .fallback
    case .ok(let feat):
        guard compileMQFeatureToRPN(feat, into: &buf), buf.canLazyFormat else {
            return .fallback
        }
        classifyMQFeatureEnv(feat, into: &envMask)
        return .ok(())
    case .failed:
        break
    }

    let savedBuf = buf
    let savedMask = envMask
    var condCursor = block
    switch consumeFastMQCondition(&condCursor, context: context, in: reader, buf: &buf, envMask: &envMask) {
    case .fallback:
        return .fallback
    case .ok:
        guard condCursor.atEnd, buf.updateLastOp({ CompiledQueryFormatMeta.addOuterParenWrap(&$0) }) else {
            return .fallback
        }
        return .ok(())
    case .failed:
        buf = savedBuf
        envMask = savedMask
    }

    var validCursor = origBlock
    guard validCursor.consumeAnyValue(in: reader) else {
        return .failed
    }
    var enclosedAtom = reader.tokenRangeAtom(UInt32(origBlock.index), UInt32(origBlock.end), 0)
    let enclosedStr = mqSwiftString(from: enclosedAtom.releaseString())
    let aux = encodeGeneralEnclosedAux(name: "", text: enclosedStr)
    guard aux != 0,
        buf.appendLeaf(
            WebCore.MQ.CompiledQueryOp(opcode: CompiledQueryOpcode.unknown, cmpAndUnit: 0, aux: aux, reserved: 0, value: 0.0)
        )
    else {
        return .fallback
    }
    return .ok(())
}

private func consumeFastMQCondition(
    _ cursor: inout QueryTokenCursor,
    context: GenericMQParserContext,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    buf: inout CompiledQueryOpBuffer,
    envMask: inout UInt16
) -> FastQueryParseResult<GenericMQLogicalOp> {
    if cursor.isIdent3(reader, 0x6E, 0x6F, 0x74) {
        cursor.index += 1
        cursor.consumeWhitespace(in: reader)
        switch consumeFastMQQueryInParens(&cursor, context: context, in: reader, buf: &buf, envMask: &envMask) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok:
            guard cursor.atEnd else { return .failed }
            guard buf.appendUnary(CompiledQueryOpcode.not) else { return .fallback }
            return .ok(.not)
        }
    }
    var count = 0
    var logicalOp: GenericMQLogicalOp = .and
    repeat {
        if count > 0 {
            guard !cursor.atEnd, reader.type(cursor.index) == QueryTokenCursor.tokIdent else { break }
            let nextOp: GenericMQLogicalOp
            if cursor.isIdent3(reader, 0x61, 0x6E, 0x64) {
                nextOp = .and
            } else if cursor.isIdent2(reader, 0x6F, 0x72) {
                nextOp = .or
            } else {
                break
            }
            cursor.index += 1
            cursor.consumeWhitespace(in: reader)
            if count > 1 && logicalOp != nextOp {
                return .failed
            }
            logicalOp = nextOp
        }
        switch consumeFastMQQueryInParens(&cursor, context: context, in: reader, buf: &buf, envMask: &envMask) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok: break
        }
        if count > 0 {
            let comb = (logicalOp == .and) ? CompiledQueryOpcode.and : CompiledQueryOpcode.or
            guard buf.appendBinary(comb) else { return .fallback }
        }
        count += 1
    } while !cursor.atEnd
    return count > 0 ? .ok(logicalOp) : .failed
}

private struct FastParsedMQItem {
    var flags: UInt8 = 0
    var typeMode: UInt8 = 0
    var opStart: UInt8 = 0
    var opCount: UInt8 = 0
    var envMask: UInt16 = 0
    var typeTokenIndex: UInt32 = 0
}

private func classifyMediaTypeToken(
    at idx: Int,
    in reader: borrowing WebCore.CSSStringBuilderFacade
) -> UInt8? {
    let len = reader.valueLength(idx)
    switch len {
    case 2:
        let c0 = reader.valueCharacter(idx, 0) | 0x20
        let c1 = reader.valueCharacter(idx, 1) | 0x20
        if c0 == 0x6F && c1 == 0x72 { return nil }
        return 4
    case 3:
        let c0 = reader.valueCharacter(idx, 0) | 0x20
        let c1 = reader.valueCharacter(idx, 1) | 0x20
        let c2 = reader.valueCharacter(idx, 2) | 0x20
        if c0 == 0x6E && c1 == 0x6F && c2 == 0x74 { return nil }
        if c0 == 0x61 && c1 == 0x6E && c2 == 0x64 { return nil }
        if c0 == 0x61 && c1 == 0x6C && c2 == 0x6C { return 3 }
        return 4
    case 4:
        let c0 = reader.valueCharacter(idx, 0) | 0x20
        let c1 = reader.valueCharacter(idx, 1) | 0x20
        let c2 = reader.valueCharacter(idx, 2) | 0x20
        let c3 = reader.valueCharacter(idx, 3) | 0x20
        if c0 == 0x6F && c1 == 0x6E && c2 == 0x6C && c3 == 0x79 { return nil }
        return 4
    case 5:
        let c0 = reader.valueCharacter(idx, 0) | 0x20
        let c1 = reader.valueCharacter(idx, 1) | 0x20
        let c2 = reader.valueCharacter(idx, 2) | 0x20
        let c3 = reader.valueCharacter(idx, 3) | 0x20
        let c4 = reader.valueCharacter(idx, 4) | 0x20
        if c0 == 0x6C && c1 == 0x61 && c2 == 0x79 && c3 == 0x65 && c4 == 0x72 { return nil }
        if c0 == 0x70 && c1 == 0x72 && c2 == 0x69 && c3 == 0x6E && c4 == 0x74 { return 2 }
        return 4
    case 6:
        if (reader.valueCharacter(idx, 0) | 0x20) == 0x73
            && (reader.valueCharacter(idx, 1) | 0x20) == 0x63
            && (reader.valueCharacter(idx, 2) | 0x20) == 0x72
            && (reader.valueCharacter(idx, 3) | 0x20) == 0x65
            && (reader.valueCharacter(idx, 4) | 0x20) == 0x65
            && (reader.valueCharacter(idx, 5) | 0x20) == 0x6E
        {
            return 1
        }
        return 4
    default:
        return 4
    }
}

func appendOpBufferToShared(
    _ opBuf: borrowing CompiledQueryOpBuffer,
    into sharedOps: inout InlineArray<32, WebCore.MQ.CompiledQueryOp>,
    sharedCount: inout Int
) -> (start: UInt8, count: UInt8)? {
    guard opBuf.count <= 8, sharedCount + opBuf.count <= 32 else { return nil }
    let start = UInt8(sharedCount)
    if opBuf.count > 0 { sharedOps[sharedCount] = opBuf.op0 }
    if opBuf.count > 1 { sharedOps[sharedCount + 1] = opBuf.op1 }
    if opBuf.count > 2 { sharedOps[sharedCount + 2] = opBuf.op2 }
    if opBuf.count > 3 { sharedOps[sharedCount + 3] = opBuf.op3 }
    if opBuf.count > 4 { sharedOps[sharedCount + 4] = opBuf.op4 }
    if opBuf.count > 5 { sharedOps[sharedCount + 5] = opBuf.op5 }
    if opBuf.count > 6 { sharedOps[sharedCount + 6] = opBuf.op6 }
    if opBuf.count > 7 { sharedOps[sharedCount + 7] = opBuf.op7 }
    sharedCount += opBuf.count
    return (start, UInt8(opBuf.count))
}

private func consumeFastSingleMediaQuery(
    _ range: inout QueryTokenCursor,
    context: GenericMQParserContext,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    sharedOps: inout InlineArray<32, WebCore.MQ.CompiledQueryOp>,
    sharedOpsCount: inout Int
) -> FastParsedMQItem? {
    range.consumeWhitespace(in: reader)
    guard !range.atEnd else { return nil }

    let saved = range
    var condBuf = CompiledQueryOpBuffer()
    var condMask: UInt16 = 0
    switch consumeFastMQCondition(&range, context: context, in: reader, buf: &condBuf, envMask: &condMask) {
    case .fallback:
        return nil
    case .ok where range.atEnd && condBuf.stackDepth == 1 && condBuf.canLazyFormat:
        guard let slice = appendOpBufferToShared(condBuf, into: &sharedOps, sharedCount: &sharedOpsCount) else {
            return nil
        }
        let flags: UInt8 = 4 | (UInt8(condMask & 0x07) << 3)
        return FastParsedMQItem(flags: flags, typeMode: 0, opStart: slice.start, opCount: slice.count, envMask: condMask)
    default:
        break
    }

    range = saved
    var flags: UInt8 = 0
    if range.isIdent3(reader, 0x6E, 0x6F, 0x74) {
        flags = 1
        range.index += 1
        range.consumeWhitespace(in: reader)
    } else if range.isIdent4(reader, 0x6F, 0x6E, 0x6C, 0x79) {
        flags = 2
        range.index += 1
        range.consumeWhitespace(in: reader)
    }

    guard !range.atEnd, reader.type(range.index) == QueryTokenCursor.tokIdent,
        let typeMode = classifyMediaTypeToken(at: range.index, in: reader)
    else {
        return nil
    }
    let typeIdx = UInt32(range.index)
    range.index += 1
    range.consumeWhitespace(in: reader)

    if range.atEnd {
        return FastParsedMQItem(flags: flags, typeMode: typeMode, opStart: 0, opCount: 0, envMask: 0, typeTokenIndex: typeIdx)
    }

    guard range.isIdent3(reader, 0x61, 0x6E, 0x64) else { return nil }
    range.index += 1
    range.consumeWhitespace(in: reader)

    var opBuf = CompiledQueryOpBuffer()
    var envMask: UInt16 = 0
    guard
        case .ok(let topOp) = consumeFastMQCondition(&range, context: context, in: reader, buf: &opBuf, envMask: &envMask),
        range.atEnd,
        topOp != .or,
        opBuf.stackDepth == 1,
        opBuf.canLazyFormat,
        let slice = appendOpBufferToShared(opBuf, into: &sharedOps, sharedCount: &sharedOpsCount)
    else {
        return nil
    }
    flags |= 4 | (UInt8(envMask & 0x07) << 3)
    return FastParsedMQItem(flags: flags, typeMode: typeMode, opStart: slice.start, opCount: slice.count, envMask: envMask, typeTokenIndex: typeIdx)
}

func makeUnicodeAtomString(_ string: Swift.String) -> WTF.AtomString {
    var text = string.utf8Span
    if text.checkForASCII() {
        return WTF.AtomString(WTF.String(WTF.latin1CharactersOfBytes(text.span)))
    }
    let units = Array(string.utf16)
    return WTF.AtomString(WTF.String(units.span))
}

private func emitFastMQTypeAtom(
    mode: UInt8,
    tokenIndex: UInt32,
    emptyAtom: borrowing WTF.AtomString,
    output: borrowing WebCore.CSSStringBuilderFacade
) -> WTF.AtomString {
    switch mode {
    case 0: return copy emptyAtom
    case 1: return output.tokenRangeAtom(0, 0, 1)
    case 2: return output.tokenRangeAtom(0, 0, 2)
    case 3: return output.tokenRangeAtom(0, 0, 3)
    default: return output.tokenRangeAtom(tokenIndex, tokenIndex + 1, 4)
    }
}

private func tryFastParseMediaQueryListIntoFacade(
    _ output: inout WebCore.CSSStringBuilderFacade,
    context: GenericMQParserContext
) -> Bool {
    let tokCount = output.count()
    guard tokCount > 0 else { return false }
    var cursor = QueryTokenCursor(index: 0, end: tokCount)
    cursor.consumeWhitespace(in: output)
    if cursor.atEnd {
        return true
    }
    var items = InlineArray<8, FastParsedMQItem>(repeating: FastParsedMQItem())
    var sharedOps = InlineArray<32, WebCore.MQ.CompiledQueryOp>(repeating: WebCore.MQ.CompiledQueryOp())
    var itemCount = 0
    var sharedOpsCount = 0

    while true {
        guard itemCount < 8 else { return false }
        let startIdx = cursor.index
        while !cursor.atEnd && output.type(cursor.index) != QueryTokenCursor.tokComma {
            cursor.consumeComponentValue(in: output)
        }
        var sub = QueryTokenCursor(index: startIdx, end: cursor.index)
        guard
            let parsed = consumeFastSingleMediaQuery(
                &sub,
                context: context,
                in: output,
                sharedOps: &sharedOps,
                sharedOpsCount: &sharedOpsCount
            )
        else {
            return false
        }
        items[itemCount] = parsed
        itemCount += 1
        if cursor.atEnd {
            break
        }
        cursor.index += 1
        cursor.consumeWhitespace(in: output)
        if cursor.atEnd {
            return false
        }
    }

    let emptyAtom = WTF.AtomString()
    let totalCount = UInt32(itemCount)
    for i in 0..<itemCount {
        let item = items[i]
        let endOp = Int(item.opStart) + Int(item.opCount)
        for opIdx in Int(item.opStart)..<endOp {
            output.appendCompiledOp(sharedOps[opIdx])
        }
        let typeAtom = emitFastMQTypeAtom(
            mode: item.typeMode,
            tokenIndex: item.typeTokenIndex,
            emptyAtom: emptyAtom,
            output: output
        )
        let packedMeta = UInt64(item.flags) | (UInt64(item.envMask) << 8)
        _ = output.queryStep(packedMeta, totalCount, typeAtom)
    }
    return true
}

func parseMediaQueryListIntoFacade(
    _ output: inout WebCore.CSSStringBuilderFacade,
    contextFlags: UInt8
) {
    let ctx = parserContextFromFlags(contextFlags)
    if tryFastParseMediaQueryListIntoFacade(&output, context: ctx) {
        return
    }
    let emptyAtom = WTF.AtomString()
    let input = mqSwiftString(from: output.queryStep(0, UInt32.max, emptyAtom))
    let list = MediaQueryParserEngine.parse(input, context: ctx)
    let totalCount = UInt32(clamping: list.count)
    for query in list {
        var flags: UInt8 = 0
        if let prefix = query.prefix {
            switch prefix {
            case .not: flags = 1
            case .only: flags = 2
            }
        }
        var compiledHint: UInt32 = 0
        var envMask: UInt16 = 0
        if let cond = query.condition {
            envMask = computeMQConditionEnvMask(cond)
            flags |= 4 | (UInt8(envMask & 0x07) << 3)
            var opBuf = CompiledQueryOpBuffer()
            if compileMQConditionToRPN(cond, into: &opBuf) && opBuf.stackDepth == 1 {
                if !opBuf.canLazyFormat {
                    output.appendPlainString(GenericMQSerializer.serializeCondition(cond))
                }
                opBuf.emit(to: &output)
            } else {
                let condText = GenericMQSerializer.serializeCondition(cond)
                output.appendPlainString(condText)
                let entry = CompiledMQEntry(condition: cond, text: condText, envMask: envMask)
                compiledHint = storeCompiledMQCondition(contextFlags: contextFlags, entry: entry)
            }
        }
        let typeAtom = query.mediaType.isEmpty ? emptyAtom : makeUnicodeAtomString(query.mediaType)
        let packedMeta = UInt64(flags) | (UInt64(envMask) << 8) | (UInt64(compiledHint) << 32)
        _ = output.queryStep(packedMeta, totalCount, typeAtom)
    }
}

func parseMediaConditionIntoFacade(
    _ output: inout WebCore.CSSStringBuilderFacade,
    contextFlags: UInt8
) {
    let ctx = parserContextFromFlags(contextFlags)
    let tokCount = output.count()
    if tokCount > 0 {
        var cursor = QueryTokenCursor(index: 0, end: tokCount)
        cursor.consumeWhitespace(in: output)
        if !cursor.atEnd {
            var opBuf = CompiledQueryOpBuffer()
            var envMask: UInt16 = 0
            if case .ok = consumeFastMQCondition(&cursor, context: ctx, in: output, buf: &opBuf, envMask: &envMask),
                cursor.atEnd,
                opBuf.stackDepth == 1,
                opBuf.canLazyFormat
            {
                opBuf.emit(to: &output)
                let flags: UInt8 = 4 | (UInt8(envMask & 0x07) << 3)
                let packedMeta = UInt64(flags) | (UInt64(envMask) << 8)
                _ = output.queryStep(packedMeta, 1, WTF.AtomString())
                return
            }
        }
    }
    let emptyAtom = WTF.AtomString()
    let input = mqSwiftString(from: output.queryStep(0, UInt32.max, emptyAtom))
    let cursor = GenericMQTokenCursor(source: input)
    guard let query = MediaQueryParserEngine.parseCondition(cursor, context: ctx) else {
        return
    }
    var flags: UInt8 = 0
    var compiledHint: UInt32 = 0
    var envMask: UInt16 = 0
    if let cond = query.condition {
        envMask = computeMQConditionEnvMask(cond)
        flags |= 4 | (UInt8(envMask & 0x07) << 3)
        var opBuf = CompiledQueryOpBuffer()
        if compileMQConditionToRPN(cond, into: &opBuf) && opBuf.stackDepth == 1 {
            if !opBuf.canLazyFormat {
                output.appendPlainString(GenericMQSerializer.serializeCondition(cond))
            }
            opBuf.emit(to: &output)
        } else {
            let condText = GenericMQSerializer.serializeCondition(cond)
            output.appendPlainString(condText)
            let entry = CompiledMQEntry(condition: cond, text: condText, envMask: envMask)
            compiledHint = storeCompiledMQCondition(contextFlags: contextFlags, entry: entry)
        }
    }
    let typeAtom = query.mediaType.isEmpty ? emptyAtom : makeUnicodeAtomString(query.mediaType)
    let packedMeta = UInt64(flags) | (UInt64(envMask) << 8) | (UInt64(compiledHint) << 32)
    _ = output.queryStep(packedMeta, 1, typeAtom)
}

@inline(always)
private func evaluateMQCompiledLeaf(
    _ op: WebCore.MQ.CompiledQueryOp,
    flags: UInt32,
    fullPacked: UInt64,
    vw: Double,
    vh: Double,
    widthTicks: Int32,
    heightTicks: Int32,
    rootFontPx: Double,
    elemFontPx: Double,
    viewMediaType: MediaTypeKind,
    deviceScaleFactor: Float,
    screenW: Float,
    screenH: Float
) -> UInt8 {
    let cmp = op.cmpAndUnit & 0x07
    let unit = op.cmpAndUnit >> 3

    switch op.opcode {
    case CompiledQueryOpcode.isFalse:
        return 0
    case CompiledQueryOpcode.isTrue:
        return 1
    case CompiledQueryOpcode.unknown:
        return 2

    case CompiledQueryOpcode.width, CompiledQueryOpcode.height:
        let actualTicks = op.opcode == CompiledQueryOpcode.width ? widthTicks : heightTicks
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return actualTicks != 0 ? 1 : 0
        }
        if unit == CompiledQueryOpcode.unitPx {
            return compiledQueryCompare(cmp, actualTicks, GenericMQEvaluator.toLayoutUnitRaw(op.value))
        }
        let px: Double
        switch unit {
        case CompiledQueryOpcode.unitEm: px = op.value * elemFontPx
        case CompiledQueryOpcode.unitRem: px = op.value * rootFontPx
        case CompiledQueryOpcode.unitVw: px = op.value * vw * 0.01
        case CompiledQueryOpcode.unitVh: px = op.value * vh * 0.01
        case CompiledQueryOpcode.unitVmin: px = op.value * min(vw, vh) * 0.01
        case CompiledQueryOpcode.unitVmax: px = op.value * max(vw, vh) * 0.01
        default: return 2
        }
        return compiledQueryCompare(cmp, actualTicks, GenericMQEvaluator.toLayoutUnitRaw(px))

    case CompiledQueryOpcode.orientation:
        let id: UInt16
        if (flags & MediaQueryEnvironment.flagQuirkPreventLandscape) != 0 || Float(vh) >= Float(vw) {
            id = WebCore.CSSValueID.Portrait.rawValue
        } else {
            id = WebCore.CSSValueID.Landscape.rawValue
        }
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.prefersColorScheme:
        #if ENABLE_DARK_MODE_CSS
        let id =
            (flags & MediaQueryEnvironment.flagDarkColorScheme) != 0
            ? WebCore.CSSValueID.Dark.rawValue
            : WebCore.CSSValueID.Light.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)
        #else
        return 2
        #endif

    case CompiledQueryOpcode.aspectRatio:
        let w = Float(vw)
        let h = Float(vh)
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return w != 0.0 ? 1 : 0
        }
        let den = Double(op.reserved)
        let lhs = den != 0.0 ? Double(w) * den : 0.0
        let rhs = den != 0.0 ? Double(h) * op.value : 1.0
        return compiledQueryCompare(cmp, lhs, rhs)

    case CompiledQueryOpcode.resolution:
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return deviceScaleFactor != 0.0 ? 1 : 0
        }
        return compiledQueryCompare(cmp, deviceScaleFactor, Float(op.value))

    case CompiledQueryOpcode.devicePixelRatio:
        let cur = Double(deviceScaleFactor)
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return cur != 0.0 ? 1 : 0
        }
        return compiledQueryCompare(cmp, cur, op.value)

    default:
        return evaluateMQCompiledLeafRare(
            op,
            flags: flags,
            fullPacked: fullPacked,
            vw: vw,
            vh: vh,
            rootFontPx: rootFontPx,
            elemFontPx: elemFontPx,
            viewMediaType: viewMediaType,
            screenW: screenW,
            screenH: screenH
        )
    }
}

@inline(never)
private func evaluateMQCompiledLeafRare(
    _ op: WebCore.MQ.CompiledQueryOp,
    flags: UInt32,
    fullPacked: UInt64,
    vw: Double,
    vh: Double,
    rootFontPx: Double,
    elemFontPx: Double,
    viewMediaType: MediaTypeKind,
    screenW: Float,
    screenH: Float
) -> UInt8 {
    let cmp = op.cmpAndUnit & 0x07
    let unit = op.cmpAndUnit >> 3

    switch op.opcode {
    case CompiledQueryOpcode.deviceWidth, CompiledQueryOpcode.deviceHeight:
        let actualTicks = GenericMQEvaluator.toLayoutUnitRaw(
            Double(op.opcode == CompiledQueryOpcode.deviceWidth ? screenW : screenH)
        )
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return actualTicks != 0 ? 1 : 0
        }
        let px: Double
        switch unit {
        case CompiledQueryOpcode.unitPx: px = op.value
        case CompiledQueryOpcode.unitEm: px = op.value * elemFontPx
        case CompiledQueryOpcode.unitRem: px = op.value * rootFontPx
        case CompiledQueryOpcode.unitVw: px = op.value * vw * 0.01
        case CompiledQueryOpcode.unitVh: px = op.value * vh * 0.01
        case CompiledQueryOpcode.unitVmin: px = op.value * min(vw, vh) * 0.01
        case CompiledQueryOpcode.unitVmax: px = op.value * max(vw, vh) * 0.01
        default: return 2
        }
        return compiledQueryCompare(cmp, actualTicks, GenericMQEvaluator.toLayoutUnitRaw(px))

    case CompiledQueryOpcode.deviceAspectRatio:
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return screenW != 0.0 ? 1 : 0
        }
        let den = Double(op.reserved)
        let lhs = den != 0.0 ? Double(screenW) * den : 0.0
        let rhs = den != 0.0 ? Double(screenH) * op.value : 1.0
        return compiledQueryCompare(cmp, lhs, rhs)

    case CompiledQueryOpcode.hover:
        let hoverMask =
            MediaQueryEnvironment.flagQuirkSupportHover
            | MediaQueryEnvironment.flagDesktopPointingDevice
            | MediaQueryEnvironment.flagPrimaryHoverSupported
        let id =
            (flags & hoverMask) != 0
            ? WebCore.CSSValueID.Hover.rawValue
            : WebCore.CSSValueID.None.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.anyHover:
        let hoverMask =
            MediaQueryEnvironment.flagQuirkSupportHover
            | MediaQueryEnvironment.flagDesktopPointingDevice
            | MediaQueryEnvironment.flagAnyHoverSupported
        let id =
            (flags & hoverMask) != 0
            ? WebCore.CSSValueID.Hover.rawValue
            : WebCore.CSSValueID.None.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.pointer:
        if (flags & MediaQueryEnvironment.flagDesktopPointingDevice) != 0 {
            return compiledQueryEvalIdent(cmp, op.aux, WebCore.CSSValueID.Fine.rawValue)
        }
        let hasFine = (flags & MediaQueryEnvironment.flagPrimaryPointerFine) != 0
        let hasCoarse =
            (flags & MediaQueryEnvironment.flagPrimaryPointerCoarse) != 0
            && (flags & MediaQueryEnvironment.flagQuirkHideCoarsePointer) == 0
        if !hasFine && !hasCoarse {
            return compiledQueryEvalIdent(cmp, op.aux, WebCore.CSSValueID.None.rawValue)
        }
        return compiledQueryEvalIdentPair(
            cmp,
            op.aux,
            hasFine ? WebCore.CSSValueID.Fine.rawValue : 0,
            hasCoarse ? WebCore.CSSValueID.Coarse.rawValue : 0
        )

    case CompiledQueryOpcode.anyPointer:
        if (flags & MediaQueryEnvironment.flagDesktopPointingDevice) != 0 {
            return compiledQueryEvalIdent(cmp, op.aux, WebCore.CSSValueID.Fine.rawValue)
        }
        let hasFine = (flags & MediaQueryEnvironment.flagAnyPointerFine) != 0
        let hasCoarse = (flags & MediaQueryEnvironment.flagAnyPointerCoarse) != 0
        if !hasFine && !hasCoarse {
            return compiledQueryEvalIdentPair(cmp, op.aux, WebCore.CSSValueID.None.rawValue)
        }
        return compiledQueryEvalIdentPair(
            cmp,
            op.aux,
            hasFine ? WebCore.CSSValueID.Fine.rawValue : 0,
            hasCoarse ? WebCore.CSSValueID.Coarse.rawValue : 0
        )

    case CompiledQueryOpcode.prefersReducedMotion:
        let id =
            (flags & MediaQueryEnvironment.flagPrefersReducedMotion) != 0
            ? WebCore.CSSValueID.Reduce.rawValue
            : WebCore.CSSValueID.NoPreference.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.prefersContrast:
        let id: UInt16
        switch UInt8((fullPacked >> 50) & 0x03) {
        case 1: id = WebCore.CSSValueID.More.rawValue
        case 2: id = WebCore.CSSValueID.Less.rawValue
        default: id = WebCore.CSSValueID.NoPreference.rawValue
        }
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.prefersDarkInterface:
        let darkMask =
            MediaQueryEnvironment.flagUseSystemAppearance
            | MediaQueryEnvironment.flagPageUseDarkAppearance
        let id =
            (flags & darkMask) == darkMask
            ? WebCore.CSSValueID.Prefers.rawValue
            : WebCore.CSSValueID.NoPreference.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.scripting:
        let id =
            (flags & MediaQueryEnvironment.flagCanExecuteScripts) != 0
            ? WebCore.CSSValueID.Enabled.rawValue
            : WebCore.CSSValueID.None.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.update:
        let id =
            (viewMediaType == .print)
            ? WebCore.CSSValueID.None.rawValue
            : WebCore.CSSValueID.Fast.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.overflowBlock:
        let isPaged = (viewMediaType == .print) || (flags & MediaQueryEnvironment.flagIsPaginated) != 0
        let id = isPaged ? WebCore.CSSValueID.Paged.rawValue : WebCore.CSSValueID.Scroll.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.overflowInline:
        return compiledQueryEvalIdent(cmp, op.aux, WebCore.CSSValueID.Scroll.rawValue)

    case CompiledQueryOpcode.invertedColors:
        let id =
            (flags & MediaQueryEnvironment.flagInvertedColors) != 0
            ? WebCore.CSSValueID.Inverted.rawValue
            : WebCore.CSSValueID.None.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.colorGamut:
        return compiledQueryEvalIdentPair(
            cmp,
            op.aux,
            WebCore.CSSValueID.SRGB.rawValue,
            (flags & MediaQueryEnvironment.flagExtendedColor) != 0 ? WebCore.CSSValueID.P3.rawValue : 0
        )

    case CompiledQueryOpcode.dynamicRange:
        return compiledQueryEvalIdentPair(
            cmp,
            op.aux,
            WebCore.CSSValueID.Standard.rawValue,
            (flags & MediaQueryEnvironment.flagSupportsHDR) != 0 ? WebCore.CSSValueID.High.rawValue : 0
        )

    case CompiledQueryOpcode.forcedColors:
        return compiledQueryEvalIdentPair(cmp, op.aux, WebCore.CSSValueID.None.rawValue)

    case CompiledQueryOpcode.scan:
        return 0

    case CompiledQueryOpcode.displayMode:
        #if ENABLE_APPLICATION_MANIFEST
        #if ENABLE_DOCUMENT_PIP
        if (flags & MediaQueryEnvironment.flagIsDocumentPiP) != 0 {
            return compiledQueryEvalIdentPair(cmp, op.aux, WebCore.CSSValueID.PictureInPicture.rawValue)
        }
        #endif
        let modeId: UInt16
        switch UInt8((fullPacked >> 52) & 0x03) {
        case 1: modeId = WebCore.CSSValueID.Fullscreen.rawValue
        case 2: modeId = WebCore.CSSValueID.Standalone.rawValue
        case 3: modeId = WebCore.CSSValueID.MinimalUi.rawValue
        default: modeId = WebCore.CSSValueID.Browser.rawValue
        }
        return compiledQueryEvalIdentPair(cmp, op.aux, modeId)
        #else
        return 2
        #endif

    case CompiledQueryOpcode.devicePosture:
        guard (flags & MediaQueryEnvironment.flagDevicePostureEnabled) != 0 else {
            return 0
        }
        let posture =
            (flags & MediaQueryEnvironment.flagDevicePostureFolded) != 0
            ? WebCore.CSSValueID.Folded.rawValue
            : WebCore.CSSValueID.Continuous.rawValue
        return compiledQueryEvalIdentPair(cmp, op.aux, posture)

    case CompiledQueryOpcode.color, CompiledQueryOpcode.monochrome, CompiledQueryOpcode.colorIndex,
        CompiledQueryOpcode.horizontalViewportSegments, CompiledQueryOpcode.verticalViewportSegments:
        let cur: Int
        switch op.opcode {
        case CompiledQueryOpcode.color:
            cur = Int((fullPacked >> 40) & 0xFF)
        case CompiledQueryOpcode.monochrome:
            cur = ((flags & MediaQueryEnvironment.flagMonochrome) != 0) ? Int((fullPacked >> 40) & 0xFF) : 0
        case CompiledQueryOpcode.colorIndex:
            cur = 0
        case CompiledQueryOpcode.horizontalViewportSegments:
            let cols = Int((fullPacked >> 56) & 0x0F)
            cur = cols > 0 ? cols : 1
        default:
            let rows = Int((fullPacked >> 60) & 0x0F)
            cur = rows > 0 ? rows : 1
        }
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return cur != 0 ? 1 : 0
        }
        return compiledQueryCompare(cmp, cur, Int(op.value))

    case CompiledQueryOpcode.grid, CompiledQueryOpcode.animation,
        CompiledQueryOpcode.transform3d, CompiledQueryOpcode.videoPlayableInline:
        let curBool: Bool
        switch op.opcode {
        case CompiledQueryOpcode.grid:
            curBool = false
        case CompiledQueryOpcode.animation:
            curBool = true
        case CompiledQueryOpcode.transform3d:
            curBool = (flags & MediaQueryEnvironment.flagCanRender3DTransforms) != 0
        default:
            curBool = (flags & MediaQueryEnvironment.flagAllowsInlineVideo) != 0
        }
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return curBool ? 1 : 0
        }
        let expected = Int(op.value)
        if expected != 0 && expected != 1 {
            return 2
        }
        return (expected == (curBool ? 1 : 0)) ? 1 : 0

    default:
        return 2
    }
}

@inline(always)
private func evaluateMQCompiledSnapLeaf(
    _ op: WebCore.MQ.CompiledQueryOp,
    flags: UInt32,
    widthTicks: Int32,
    heightTicks: Int32,
    viewMediaType: MediaTypeKind,
    deviceScaleFactor: Float
) -> UInt8 {
    let cmp = op.cmpAndUnit & 0x07
    let unit = op.cmpAndUnit >> 3

    switch op.opcode {
    case CompiledQueryOpcode.isFalse:
        return 0
    case CompiledQueryOpcode.isTrue:
        return 1
    case CompiledQueryOpcode.unknown:
        return 2

    case CompiledQueryOpcode.width, CompiledQueryOpcode.height:
        let actualTicks = op.opcode == CompiledQueryOpcode.width ? widthTicks : heightTicks
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return actualTicks != 0 ? 1 : 0
        }
        if unit == CompiledQueryOpcode.unitPx {
            return compiledQueryCompare(cmp, actualTicks, GenericMQEvaluator.toLayoutUnitRaw(op.value))
        }
        let px: Double
        switch unit {
        case CompiledQueryOpcode.unitVw: px = op.value * (Double(widthTicks) * (0.01 / 64.0))
        case CompiledQueryOpcode.unitVh: px = op.value * (Double(heightTicks) * (0.01 / 64.0))
        case CompiledQueryOpcode.unitVmin:
            px = op.value * (Double(min(widthTicks, heightTicks)) * (0.01 / 64.0))
        case CompiledQueryOpcode.unitVmax:
            px = op.value * (Double(max(widthTicks, heightTicks)) * (0.01 / 64.0))
        default: return 2
        }
        return compiledQueryCompare(cmp, actualTicks, GenericMQEvaluator.toLayoutUnitRaw(px))

    case CompiledQueryOpcode.orientation:
        let id: UInt16
        if (flags & MediaQueryEnvironment.flagQuirkPreventLandscape) != 0
            || Float(Double(heightTicks) * (1.0 / 64.0)) >= Float(Double(widthTicks) * (1.0 / 64.0))
        {
            id = WebCore.CSSValueID.Portrait.rawValue
        } else {
            id = WebCore.CSSValueID.Landscape.rawValue
        }
        return compiledQueryEvalIdent(cmp, op.aux, id)

    case CompiledQueryOpcode.prefersColorScheme:
        #if ENABLE_DARK_MODE_CSS
        let id =
            (flags & MediaQueryEnvironment.flagDarkColorScheme) != 0
            ? WebCore.CSSValueID.Dark.rawValue
            : WebCore.CSSValueID.Light.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)
        #else
        return 2
        #endif

    case CompiledQueryOpcode.aspectRatio:
        let w = Float(Double(widthTicks) * (1.0 / 64.0))
        let h = Float(Double(heightTicks) * (1.0 / 64.0))
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return w != 0.0 ? 1 : 0
        }
        let den = Double(op.reserved)
        let lhs = den != 0.0 ? Double(w) * den : 0.0
        let rhs = den != 0.0 ? Double(h) * op.value : 1.0
        return compiledQueryCompare(cmp, lhs, rhs)

    case CompiledQueryOpcode.resolution:
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return deviceScaleFactor != 0.0 ? 1 : 0
        }
        return compiledQueryCompare(cmp, deviceScaleFactor, Float(op.value))

    case CompiledQueryOpcode.devicePixelRatio:
        let cur = Double(deviceScaleFactor)
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return cur != 0.0 ? 1 : 0
        }
        return compiledQueryCompare(cmp, cur, op.value)

    default:
        return evaluateMQCompiledLeafRare(
            op,
            flags: flags,
            fullPacked: UInt64(flags),
            vw: Double(widthTicks) * (1.0 / 64.0),
            vh: Double(heightTicks) * (1.0 / 64.0),
            rootFontPx: 16.0,
            elemFontPx: 16.0,
            viewMediaType: viewMediaType,
            screenW: 0.0,
            screenH: 0.0
        )
    }
}

func evaluateCompiledMQSnapFast(
    _ compiledOps: Span<WebCore.MQ.CompiledQueryOp>,
    envMask: UInt16,
    baseFlags: UInt32,
    widthTicks presnappedWidthTicks: Int32,
    heightTicks presnappedHeightTicks: Int32,
    scaleFactor presnappedScaleFactor: Float
) -> UInt8 {
    let widthTicks = (envMask & mqEnvNeedsWidth) != 0 ? presnappedWidthTicks : 0
    let heightTicks = (envMask & mqEnvNeedsHeight) != 0 ? presnappedHeightTicks : 0
    var viewMediaType: MediaTypeKind = .screen
    if (envMask & mqEnvNeedsViewMediaType) != 0 {
        let viewTypeCode = (baseFlags >> 27) & 3
        if viewTypeCode == 1 {
            viewMediaType = .print
        } else if viewTypeCode == 2 {
            viewMediaType = .empty
        }
    }
    var deviceScaleFactor: Float = 1.0
    if (envMask & mqEnvNeedsScaleFactor) != 0 {
        switch viewMediaType {
        case .screen: deviceScaleFactor = presnappedScaleFactor
        case .print: deviceScaleFactor = 3.125
        case .empty: deviceScaleFactor = 0.0
        }
    }
    let count = compiledOps.count
    if count == 1 {
        return evaluateMQCompiledSnapLeaf(
            compiledOps[0],
            flags: baseFlags,
            widthTicks: widthTicks,
            heightTicks: heightTicks,
            viewMediaType: viewMediaType,
            deviceScaleFactor: deviceScaleFactor
        )
    }
    var stack: UInt64 = 0
    var sp: UInt32 = 0
    var idx = 0
    while idx < count {
        let op = compiledOps[idx]
        switch op.opcode {
        case CompiledQueryOpcode.not:
            guard sp >= 1 else { return 2 }
            let top = UInt8(truncatingIfNeeded: stack & 0x3)
            stack = (stack & ~UInt64(0x3)) | UInt64(compiledQueryKleeneNot(top))
        case CompiledQueryOpcode.and:
            guard sp >= 2 else { return 2 }
            let rhs = UInt8(truncatingIfNeeded: stack & 0x3)
            let lhs = UInt8(truncatingIfNeeded: (stack >> 2) & 0x3)
            stack = ((stack >> 2) & ~UInt64(0x3)) | UInt64(compiledQueryKleeneAnd(lhs, rhs))
            sp &-= 1
        case CompiledQueryOpcode.or:
            guard sp >= 2 else { return 2 }
            let rhs = UInt8(truncatingIfNeeded: stack & 0x3)
            let lhs = UInt8(truncatingIfNeeded: (stack >> 2) & 0x3)
            stack = ((stack >> 2) & ~UInt64(0x3)) | UInt64(compiledQueryKleeneOr(lhs, rhs))
            sp &-= 1
        case CompiledQueryOpcode.rangeAnd:
            guard sp >= 2 else { return 2 }
            let rhs = UInt8(truncatingIfNeeded: stack & 0x3)
            let lhs = UInt8(truncatingIfNeeded: (stack >> 2) & 0x3)
            stack = ((stack >> 2) & ~UInt64(0x3)) | UInt64(compiledQueryKleeneRangeAnd(lhs, rhs))
            sp &-= 1
        default:
            guard sp < 32 else { return 2 }
            let val = evaluateMQCompiledSnapLeaf(
                op,
                flags: baseFlags,
                widthTicks: widthTicks,
                heightTicks: heightTicks,
                viewMediaType: viewMediaType,
                deviceScaleFactor: deviceScaleFactor
            )
            stack = (stack << 2) | UInt64(val & 0x3)
            sp &+= 1
        }
        idx &+= 1
    }
    return sp == 1 ? UInt8(truncatingIfNeeded: stack & 0x3) : 2
}

private let mqFastSnapEnvMask: UInt16 =
    0x07
    | mqEnvNeedsWidth
    | mqEnvNeedsHeight
    | mqEnvNeedsScaleFactor
    | mqEnvNeedsViewMediaType
    | mqEnvNeedsDarkAppearance

@inline(always)
private func runMQCompiledRPN(
    _ compiledOps: Span<WebCore.MQ.CompiledQueryOp>,
    flags: UInt32,
    fullPacked: UInt64,
    vw: Double,
    vh: Double,
    widthTicks: Int32,
    heightTicks: Int32,
    rootFontPx: Double,
    elemFontPx: Double,
    viewMediaType: MediaTypeKind,
    deviceScaleFactor: Float,
    screenW: Float,
    screenH: Float
) -> UInt16 {
    let count = compiledOps.count
    if count == 1 {
        return UInt16(
            evaluateMQCompiledLeaf(
                compiledOps[0],
                flags: flags,
                fullPacked: fullPacked,
                vw: vw,
                vh: vh,
                widthTicks: widthTicks,
                heightTicks: heightTicks,
                rootFontPx: rootFontPx,
                elemFontPx: elemFontPx,
                viewMediaType: viewMediaType,
                deviceScaleFactor: deviceScaleFactor,
                screenW: screenW,
                screenH: screenH
            )
        )
    }
    var stack: UInt64 = 0
    var sp: UInt32 = 0
    var idx = 0
    while idx < count {
        let op = compiledOps[idx]
        switch op.opcode {
        case CompiledQueryOpcode.not:
            guard sp >= 1 else { return 2 }
            let top = UInt8(truncatingIfNeeded: stack & 0x3)
            stack = (stack & ~UInt64(0x3)) | UInt64(compiledQueryKleeneNot(top))
        case CompiledQueryOpcode.and:
            guard sp >= 2 else { return 2 }
            let rhs = UInt8(truncatingIfNeeded: stack & 0x3)
            let lhs = UInt8(truncatingIfNeeded: (stack >> 2) & 0x3)
            stack = ((stack >> 2) & ~UInt64(0x3)) | UInt64(compiledQueryKleeneAnd(lhs, rhs))
            sp &-= 1
        case CompiledQueryOpcode.or:
            guard sp >= 2 else { return 2 }
            let rhs = UInt8(truncatingIfNeeded: stack & 0x3)
            let lhs = UInt8(truncatingIfNeeded: (stack >> 2) & 0x3)
            stack = ((stack >> 2) & ~UInt64(0x3)) | UInt64(compiledQueryKleeneOr(lhs, rhs))
            sp &-= 1
        case CompiledQueryOpcode.rangeAnd:
            guard sp >= 2 else { return 2 }
            let rhs = UInt8(truncatingIfNeeded: stack & 0x3)
            let lhs = UInt8(truncatingIfNeeded: (stack >> 2) & 0x3)
            stack = ((stack >> 2) & ~UInt64(0x3)) | UInt64(compiledQueryKleeneRangeAnd(lhs, rhs))
            sp &-= 1
        default:
            guard sp < 32 else { return 2 }
            let val = evaluateMQCompiledLeaf(
                op,
                flags: flags,
                fullPacked: fullPacked,
                vw: vw,
                vh: vh,
                widthTicks: widthTicks,
                heightTicks: heightTicks,
                rootFontPx: rootFontPx,
                elemFontPx: elemFontPx,
                viewMediaType: viewMediaType,
                deviceScaleFactor: deviceScaleFactor,
                screenW: screenW,
                screenH: screenH
            )
            stack = (stack << 2) | UInt64(val & 0x3)
            sp &+= 1
        }
        idx &+= 1
    }
    return sp == 1 ? UInt16(truncatingIfNeeded: stack & 0x3) : 2
}

@inline(never)
private func evaluateMQCollectDepsSlowPath(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    packed packed0: UInt64
) -> UInt16 {
    let contextFlags = UInt8(truncatingIfNeeded: packed0 >> 32) & 0x07
    let hint: UInt32 = (packed0 & (1 << 63)) != 0 ? UInt32(truncatingIfNeeded: packed0 >> 35) : 0
    if hint != 0, let hit = lookupCompiledMQByHint(hint, contextFlags: contextFlags) {
        return (hit.envMask & 0x07) << 8
    }
    let conditionText = mqSwiftString(from: evaluator.stringAt(0))
    if let compiled = lookupCompiledMQCondition(conditionText, contextFlags: contextFlags) {
        return (compiled.envMask & 0x07) << 8
    }
    let ctx = parserContextFromFlags(contextFlags)
    var cursor = GenericMQTokenCursor(source: conditionText)
    cursor.consumeWhitespace()
    guard let parsed = GenericMediaQueryParser.consumeCondition(&cursor, context: ctx) else {
        return 0
    }
    let computedMask = computeMQConditionEnvMask(parsed)
    storeCompiledMQCondition(
        contextFlags: contextFlags,
        entry: CompiledMQEntry(condition: parsed, text: conditionText, envMask: computedMask)
    )
    return (computedMask & 0x07) << 8
}

@inline(never)
private func evaluateMQCompiledWithCallbacks(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    compiledOps: Span<WebCore.MQ.CompiledQueryOp>,
    envMask mask: UInt16,
    baseEnvFlags: UInt64,
    hasSnap: Bool,
    widthTicks presnappedWidthTicks: Int32,
    heightTicks presnappedHeightTicks: Int32,
    scaleFactor presnappedScaleFactor: Float
) -> UInt16 {
    let fullPacked: UInt64
    if (mask & mqEnvNeedsExtended) != 0 {
        fullPacked = baseEnvFlags | evaluator.extraFlags(0)
    } else if (mask & mqEnvNeedsHoverPointer) != 0 {
        fullPacked = baseEnvFlags | UInt64(UInt32(truncatingIfNeeded: evaluator.extraFlags(1)))
    } else {
        fullPacked = baseEnvFlags
    }
    let flags = UInt32(truncatingIfNeeded: fullPacked)

    let vw: Double
    let vh: Double
    let widthTicks: Int32
    let heightTicks: Int32
    if hasSnap {
        widthTicks = (mask & mqEnvNeedsWidth) != 0 ? presnappedWidthTicks : 0
        heightTicks = (mask & mqEnvNeedsHeight) != 0 ? presnappedHeightTicks : 0
        vw = (mask & mqEnvNeedsWidth) != 0 ? Double(presnappedWidthTicks) * (1.0 / 64.0) : 0.0
        vh = (mask & mqEnvNeedsHeight) != 0 ? Double(presnappedHeightTicks) * (1.0 / 64.0) : 0.0
    } else {
        vw = (mask & mqEnvNeedsWidth) != 0 ? evaluator.metricAt(0) : 0.0
        vh = (mask & mqEnvNeedsHeight) != 0 ? evaluator.metricAt(1) : 0.0
        widthTicks = (mask & mqEnvNeedsWidth) != 0 ? GenericMQEvaluator.toLayoutUnitRaw(vw) : 0
        heightTicks = (mask & mqEnvNeedsHeight) != 0 ? GenericMQEvaluator.toLayoutUnitRaw(vh) : 0
    }

    var rootFontPx: Double = 16.0
    var elemFontPx: Double = 16.0
    if (mask & mqEnvNeedsRootFont) != 0 {
        let rf = evaluator.metricAt(2)
        rootFontPx = rf > 0.0 ? rf : 16.0
        elemFontPx = rootFontPx
    }
    if (mask & mqEnvNeedsElemFont) != 0 {
        let ef = evaluator.metricAt(9)
        if ef > 0.0 {
            elemFontPx = ef
        } else {
            if (mask & mqEnvNeedsRootFont) == 0 {
                let rf = evaluator.metricAt(2)
                rootFontPx = rf > 0.0 ? rf : 16.0
            }
            elemFontPx = rootFontPx
        }
    }

    var viewMediaType: MediaTypeKind = .screen
    if (mask & mqEnvNeedsViewMediaType) != 0 {
        let viewTypeCode = (flags >> 27) & 3
        if viewTypeCode == 1 {
            viewMediaType = .print
        } else if viewTypeCode == 2 {
            viewMediaType = .empty
        }
    }

    var deviceScaleFactor: Float = 1.0
    if (mask & mqEnvNeedsScaleFactor) != 0 {
        switch viewMediaType {
        case .screen: deviceScaleFactor = hasSnap ? presnappedScaleFactor : Float(evaluator.metricAt(7))
        case .print: deviceScaleFactor = 3.125
        case .empty: deviceScaleFactor = 0.0
        }
    }

    var screenW: Float = 0.0
    var screenH: Float = 0.0
    if (mask & mqEnvNeedsScreenRect) != 0 {
        screenW = Float(evaluator.metricAt(5))
        screenH = Float(evaluator.metricAt(6))
    }

    return runMQCompiledRPN(
        compiledOps,
        flags: flags,
        fullPacked: fullPacked,
        vw: vw,
        vh: vh,
        widthTicks: widthTicks,
        heightTicks: heightTicks,
        rootFontPx: rootFontPx,
        elemFontPx: elemFontPx,
        viewMediaType: viewMediaType,
        deviceScaleFactor: deviceScaleFactor,
        screenW: screenW,
        screenH: screenH
    )
}

func evaluateMediaQueryWithFacade(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    compiledOps: Span<WebCore.MQ.CompiledQueryOp>,
    envMask: UInt16,
    collectDepsOnly: Bool,
    packed packed0: UInt64,
    widthTicks presnappedWidthTicks: Int32 = 0,
    heightTicks presnappedHeightTicks: Int32 = 0,
    scaleFactor presnappedScaleFactor: Float = 1.0
) -> UInt16 {
    if collectDepsOnly {
        if envMask != 0 || !compiledOps.isEmpty {
            return (envMask & 0x07) << 8
        }
        return evaluateMQCollectDepsSlowPath(&evaluator, packed: packed0)
    }

    if !compiledOps.isEmpty {
        let baseEnvFlags = packed0 & 0xFFFF_FFFF
        let baseFlags32 = UInt32(truncatingIfNeeded: baseEnvFlags)
        if (baseFlags32 & MediaQueryEnvironment.flagHasDocument) == 0 {
            return UInt16((packed0 >> 48) & 0x03)
        }
        if (baseFlags32 & MediaQueryEnvironment.flagHasViewAndDocumentElement) == 0 {
            return 2
        }
        let hasSnap = (baseFlags32 & (1 << 31)) != 0
        if hasSnap && (envMask & ~mqFastSnapEnvMask) == 0 {
            return UInt16(
                evaluateCompiledMQSnapFast(
                    compiledOps,
                    envMask: envMask,
                    baseFlags: baseFlags32,
                    widthTicks: presnappedWidthTicks,
                    heightTicks: presnappedHeightTicks,
                    scaleFactor: presnappedScaleFactor
                )
            )
        }
        return evaluateMQCompiledWithCallbacks(
            &evaluator,
            compiledOps: compiledOps,
            envMask: envMask,
            baseEnvFlags: baseEnvFlags,
            hasSnap: hasSnap,
            widthTicks: presnappedWidthTicks,
            heightTicks: presnappedHeightTicks,
            scaleFactor: presnappedScaleFactor
        )
    }

    return evaluateMQSlowPath(&evaluator, envMask: envMask, packed: packed0)
}

@inline(never)
private func evaluateMQSlowPath(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    envMask: UInt16,
    packed packed0: UInt64
) -> UInt16 {
    let contextFlags = UInt8(truncatingIfNeeded: packed0 >> 32) & 0x07
    let hint: UInt32 = (packed0 & (1 << 63)) != 0 ? UInt32(truncatingIfNeeded: packed0 >> 35) : 0

    let resolvedEntry: CompiledMQEntry
    if hint != 0, let hit = lookupCompiledMQByHint(hint, contextFlags: contextFlags) {
        resolvedEntry = hit
    } else {
        let conditionText = mqSwiftString(from: evaluator.stringAt(0))
        if let compiled = lookupCompiledMQCondition(conditionText, contextFlags: contextFlags) {
            resolvedEntry = compiled
        } else {
            let ctx = parserContextFromFlags(contextFlags)
            var cursor = GenericMQTokenCursor(source: conditionText)
            cursor.consumeWhitespace()
            if cursor.atEnd {
                return 1
            }
            guard let parsed = GenericMediaQueryParser.consumeCondition(&cursor, context: ctx) else {
                return 2
            }
            let computedMask = computeMQConditionEnvMask(parsed)
            let created = CompiledMQEntry(
                condition: parsed,
                text: conditionText,
                envMask: computedMask
            )
            storeCompiledMQCondition(contextFlags: contextFlags, entry: created)
            resolvedEntry = created
        }
    }

    let mask = envMask != 0 ? envMask : resolvedEntry.envMask
    let baseEnvFlags = packed0 & 0xFFFF_FFFF
    let packed: UInt64
    if (mask & mqEnvNeedsExtended) != 0 {
        packed = baseEnvFlags | evaluator.extraFlags(0)
    } else if (mask & mqEnvNeedsHoverPointer) != 0 {
        packed = baseEnvFlags | UInt64(UInt32(truncatingIfNeeded: evaluator.extraFlags(1)))
    } else {
        packed = baseEnvFlags
    }

    let vw = (mask & mqEnvNeedsWidth) != 0 ? evaluator.metricAt(0) : 0.0
    let vh = (mask & mqEnvNeedsHeight) != 0 ? evaluator.metricAt(1) : 0.0

    var conv = GenericMQConversionData()
    if (mask & mqEnvNeedsRootFont) != 0 {
        let rootFont = evaluator.metricAt(2)
        conv.rootFontSizePx = rootFont > 0 ? rootFont : 16.0
        conv.fontSizePx = conv.rootFontSizePx
    }
    if (mask & mqEnvNeedsElemFont) != 0 {
        let fontPx = evaluator.metricAt(9)
        if fontPx > 0 {
            conv.fontSizePx = fontPx
        } else {
            if (mask & mqEnvNeedsRootFont) == 0 {
                let rootFont = evaluator.metricAt(2)
                conv.rootFontSizePx = rootFont > 0 ? rootFont : 16.0
            }
            conv.fontSizePx = conv.rootFontSizePx
        }
    }
    conv.viewportWidthPx = vw
    conv.viewportHeightPx = vh
    if (mask & mqEnvNeedsFontMetrics) != 0 {
        conv.xHeightPx = evaluator.metricAt(10)
        conv.capHeightPx = evaluator.metricAt(11)
        conv.chWidthPx = evaluator.metricAt(12)
        conv.icWidthPx = evaluator.metricAt(13)
        conv.lineHeightPx = evaluator.metricAt(14)
        conv.rootXHeightPx = evaluator.metricAt(15)
        conv.rootCapHeightPx = evaluator.metricAt(16)
        conv.rootChWidthPx = evaluator.metricAt(17)
        conv.rootIcWidthPx = evaluator.metricAt(18)
        conv.rootLineHeightPx = evaluator.metricAt(19)
    }
    if (mask & mqEnvNeedsViewportVariants) != 0 {
        conv.smallViewportWidthPx = evaluator.metricAt(20)
        conv.smallViewportHeightPx = evaluator.metricAt(21)
        conv.largeViewportWidthPx = evaluator.metricAt(22)
        conv.largeViewportHeightPx = evaluator.metricAt(23)
        conv.dynamicViewportWidthPx = evaluator.metricAt(24)
        conv.dynamicViewportHeightPx = evaluator.metricAt(25)
        conv.isViewportHorizontalWritingMode = evaluator.metricAt(33) >= 0.5
        conv.containerWidthPx = evaluator.metricAt(27)
        conv.containerHeightPx = evaluator.metricAt(28)
        conv.containerInlinePx = evaluator.metricAt(29)
        conv.containerBlockPx = evaluator.metricAt(30)
    }

    var env = MediaQueryEnvironment()
    if (mask & mqEnvNeedsViewMediaType) != 0 {
        let viewTypeCode = (UInt32(truncatingIfNeeded: packed) >> 27) & 3
        if viewTypeCode == 1 {
            env.viewMediaType = .print
        } else if viewTypeCode == 2 {
            env.viewMediaType = .empty
        }
    }
    env.flags = UInt32(truncatingIfNeeded: packed)
    let staticCode = UInt8((packed >> 48) & 0x03)
    switch staticCode {
    case 1: env.staticConditionResult = .isTrue
    case 2: env.staticConditionResult = .unknown
    default: env.staticConditionResult = .isFalse
    }
    env.preferredContrastCode = UInt8((packed >> 50) & 0x03)
    env.manifestDisplayModeCode = UInt8((packed >> 52) & 0x03)
    env.conversion = conv
    env.layoutWidthPx = Float(vw)
    env.layoutHeightPx = Float(vh)
    env.unzoomedWidthTicks = GenericMQEvaluator.toLayoutUnitRaw(vw)
    env.unzoomedHeightTicks = GenericMQEvaluator.toLayoutUnitRaw(vh)
    if (mask & mqEnvNeedsScreenRect) != 0 {
        env.screenWidthPx = Float(evaluator.metricAt(5))
        env.screenHeightPx = Float(evaluator.metricAt(6))
    }
    if (mask & mqEnvNeedsScaleFactor) != 0 {
        env.pageDeviceScaleFactor = Float(evaluator.metricAt(7))
    }
    env.screenDepthPerComponent = Int((packed >> 40) & 0xFF)
    let cols = Int((packed >> 56) & 0x0F)
    let rows = Int((packed >> 60) & 0x0F)
    env.viewportColumns = cols > 0 ? cols : 1
    env.viewportRows = rows > 0 ? rows : 1

    let res: GenericMQEvalResult
    if !env.hasFlag(MediaQueryEnvironment.flagHasDocument) {
        res = env.staticConditionResult
    } else if !env.hasFlag(MediaQueryEnvironment.flagHasViewAndDocumentElement) {
        res = .unknown
    } else {
        res = GenericMQEvaluator.evaluateCondition(resolvedEntry.condition, env: env)
    }
    switch res {
    case .isFalse: return 0
    case .isTrue: return 1
    case .unknown: return 2
    }
}

func evaluateIfMediaSubquery(
    _ enclosedText: Swift.String,
    contextFlags: UInt8,
    evaluator: inout WebCore.Style.QueryEvaluationFacade
) -> CQEvaluationResult {
    let baseEnv = evaluator.extraFlags(2)
    if baseEnv == 0 {
        return .unknown
    }
    defer {
        _ = evaluator.extraFlags(3)
    }
    let ctx = parserContextFromFlags(contextFlags)
    let cursor = GenericMQTokenCursor(source: "(\(enclosedText))")
    guard let mq = MediaQueryParserEngine.parseCondition(cursor, context: ctx),
        let cond = mq.condition
    else {
        return .unknown
    }
    let condText = GenericMQSerializer.serializeCondition(cond)
    let envMask = computeMQConditionEnvMask(cond)
    let hint = storeCompiledMQCondition(
        contextFlags: contextFlags,
        entry: CompiledMQEntry(condition: cond, text: condText, envMask: envMask)
    )
    let emptyOps: [WebCore.MQ.CompiledQueryOp] = []
    let packed =
        (baseEnv & 0xFFFF_FFFF)
        | (UInt64(contextFlags) << 32)
        | (hint != 0 ? ((UInt64(1) << 63) | (UInt64(hint) << 35)) : 0)
    let res = evaluateMediaQueryWithFacade(
        &evaluator,
        compiledOps: emptyOps.span,
        envMask: envMask,
        collectDepsOnly: false,
        packed: packed
    )
    return res == 1 ? .trueResult : .falseResult
}

func packCompiledStyleOps(
    propSuffix: Span<UInt8>,
    valBytes: Span<UInt8>,
    isBoolean: Bool,
    hasOuterStyleFn: Bool,
    into buf: inout CompiledQueryOpBuffer
) -> Bool {
    let pLen = propSuffix.count
    let vLen = valBytes.count
    guard pLen >= 1, pLen <= 15, vLen <= 15, pLen + vLen <= 27 else { return false }
    var stream = InlineArray<28, UInt8>(repeating: 0)
    for i in 0..<pLen { stream[i] = propSuffix[i] }
    for i in 0..<vLen { stream[pLen + i] = valBytes[i] }
    if pLen + vLen > 12 {
        let cCmp = stream[12]
        let cAux = UInt16(stream[13]) | (UInt16(stream[14]) << 8)
        var cRes: UInt32 = 0
        for i in 0..<4 { cRes |= UInt32(stream[15 + i]) << (i * 8) }
        var cVal: UInt64 = 0
        for i in 0..<8 { cVal |= UInt64(stream[19 + i]) << (i * 8) }
        guard
            buf.appendRawData(
                WebCore.MQ.CompiledQueryOp(
                    opcode: CompiledQueryOpcode.styleDataContinuation,
                    cmpAndUnit: cCmp,
                    aux: cAux,
                    reserved: cRes,
                    value: Double(bitPattern: cVal)
                )
            )
        else {
            return false
        }
    }
    let cmpUnit: UInt8 = (isBoolean ? 1 : 0) | (hasOuterStyleFn ? 2 : 0)
    let aux = UInt16(pLen) | (UInt16(vLen) << 8)
    var mRes: UInt32 = 0
    for i in 0..<4 { mRes |= UInt32(stream[i]) << (i * 8) }
    var mVal: UInt64 = 0
    for i in 0..<8 { mVal |= UInt64(stream[4 + i]) << (i * 8) }
    return buf.appendLeaf(
        WebCore.MQ.CompiledQueryOp(
            opcode: CompiledQueryOpcode.styleCustomProperty,
            cmpAndUnit: cmpUnit,
            aux: aux,
            reserved: mRes,
            value: Double(bitPattern: mVal)
        )
    )
}

func unpackCompiledStyleBytes(
    mainOp: WebCore.MQ.CompiledQueryOp,
    contOp: WebCore.MQ.CompiledQueryOp?,
    propOut: inout InlineArray<20, UInt8>,
    valOut: inout InlineArray<20, UInt8>
) -> (propLen: Int, valLen: Int)? {
    let pLen = Int(mainOp.aux & 0xFF)
    let vLen = Int(mainOp.aux >> 8)
    guard pLen >= 1, pLen <= 15, vLen <= 15, pLen + vLen <= 27 else { return nil }
    var stream = InlineArray<28, UInt8>(repeating: 0)
    let mVal = mainOp.value.bitPattern
    for i in 0..<4 { stream[i] = UInt8(truncatingIfNeeded: mainOp.reserved >> (i * 8)) }
    for i in 0..<8 { stream[4 + i] = UInt8(truncatingIfNeeded: mVal >> (i * 8)) }
    if pLen + vLen > 12 {
        guard let c = contOp else { return nil }
        stream[12] = c.cmpAndUnit
        stream[13] = UInt8(truncatingIfNeeded: c.aux)
        stream[14] = UInt8(truncatingIfNeeded: c.aux >> 8)
        let cVal = c.value.bitPattern
        for i in 0..<4 { stream[15 + i] = UInt8(truncatingIfNeeded: c.reserved >> (i * 8)) }
        for i in 0..<8 { stream[19 + i] = UInt8(truncatingIfNeeded: cVal >> (i * 8)) }
    }
    propOut[0] = 0x2D
    propOut[1] = 0x2D
    for i in 0..<pLen { propOut[2 + i] = stream[i] }
    for i in 0..<vLen { valOut[i] = stream[pLen + i] }
    return (2 + pLen, vLen)
}

private func formatCompiledUnitSuffix(_ origUnit: UInt8) -> Swift.String {
    switch origUnit {
    case CompiledQueryFormatMeta.origUnitPx: return "px"
    case CompiledQueryFormatMeta.origUnitEm: return "em"
    case CompiledQueryFormatMeta.origUnitRem: return "rem"
    case CompiledQueryFormatMeta.origUnitVw: return "vw"
    case CompiledQueryFormatMeta.origUnitVh: return "vh"
    case CompiledQueryFormatMeta.origUnitVmin: return "vmin"
    case CompiledQueryFormatMeta.origUnitVmax: return "vmax"
    case CompiledQueryFormatMeta.origUnitDppx: return "dppx"
    case CompiledQueryFormatMeta.origUnitX: return "x"
    case CompiledQueryFormatMeta.origUnitCqw: return "cqw"
    case CompiledQueryFormatMeta.origUnitCqh: return "cqh"
    case CompiledQueryFormatMeta.origUnitCqi: return "cqi"
    case CompiledQueryFormatMeta.origUnitCqb: return "cqb"
    case CompiledQueryFormatMeta.origUnitCqmin: return "cqmin"
    case CompiledQueryFormatMeta.origUnitCqmax: return "cqmax"
    default: return ""
    }
}

private func formatCompiledRangeOp(_ cmp: UInt8, flipped: Bool) -> Swift.String {
    if flipped {
        switch cmp {
        case CompiledQueryOpcode.cmpGreaterThan: return " < "
        case CompiledQueryOpcode.cmpGreaterThanOrEqual: return " <= "
        case CompiledQueryOpcode.cmpEqual: return " = "
        case CompiledQueryOpcode.cmpLessThan: return " > "
        case CompiledQueryOpcode.cmpLessThanOrEqual: return " >= "
        default: return " "
        }
    }
    switch cmp {
    case CompiledQueryOpcode.cmpLessThan: return " < "
    case CompiledQueryOpcode.cmpLessThanOrEqual: return " <= "
    case CompiledQueryOpcode.cmpEqual: return " = "
    case CompiledQueryOpcode.cmpGreaterThan: return " > "
    case CompiledQueryOpcode.cmpGreaterThanOrEqual: return " >= "
    default: return " "
    }
}

private func wrapFormattedQueryNode(_ inner: Swift.String, wraps: Int, fnWrapper: UInt8) -> Swift.String {
    guard wraps > 0 else { return inner }
    var out = inner
    var rem = wraps
    if fnWrapper == 1 {
        out = "style(" + out + ")"
        rem -= 1
    } else if fnWrapper == 2 {
        out = "scroll-state(" + out + ")"
        rem -= 1
    }
    while rem > 0 {
        out = "(" + out + ")"
        rem -= 1
    }
    return out
}

private func formatCompiledFeatureNode(
    canonical: Swift.String,
    syntax: UInt8,
    cmp: UInt8,
    valStr: Swift.String,
    wraps: Int,
    fnWrapper: UInt8
) -> Swift.String {
    switch syntax {
    case CompiledQueryFormatMeta.syntaxBoolean:
        return wrapFormattedQueryNode("(" + canonical + ")", wraps: wraps, fnWrapper: fnWrapper)
    case CompiledQueryFormatMeta.syntaxPlainEqual:
        return wrapFormattedQueryNode("(" + canonical + ": " + valStr + ")", wraps: wraps, fnWrapper: fnWrapper)
    case CompiledQueryFormatMeta.syntaxPlainMin, CompiledQueryFormatMeta.syntaxPlainMax:
        let pfx = (syntax == CompiledQueryFormatMeta.syntaxPlainMin) ? "min-" : "max-"
        let fullName: Swift.String
        if canonical.hasPrefix("-webkit-") {
            fullName = "-webkit-" + pfx + canonical.dropFirst(8)
        } else {
            fullName = pfx + canonical
        }
        return wrapFormattedQueryNode("(" + fullName + ": " + valStr + ")", wraps: wraps, fnWrapper: fnWrapper)
    case CompiledQueryFormatMeta.syntaxRangeRight:
        return wrapFormattedQueryNode("(" + canonical + formatCompiledRangeOp(cmp, flipped: false) + valStr + ")", wraps: wraps, fnWrapper: fnWrapper)
    case CompiledQueryFormatMeta.syntaxRangeLeft:
        return wrapFormattedQueryNode("(" + valStr + formatCompiledRangeOp(cmp, flipped: true) + canonical + ")", wraps: wraps, fnWrapper: fnWrapper)
    case CompiledQueryFormatMeta.syntaxRange3Left:
        return valStr + formatCompiledRangeOp(cmp, flipped: true) + canonical
    case CompiledQueryFormatMeta.syntaxRange3Right:
        return formatCompiledRangeOp(cmp, flipped: false) + valStr
    default:
        return ""
    }
}

private func formatCompiledGeneralEnclosed(_ kind: UInt16) -> Swift.String? {
    switch kind {
    case 1: return "(not print)"
    case 2: return "(not screen)"
    case 3: return "(not all)"
    case 4: return "(print)"
    case 5: return "(screen)"
    case 6: return "(all)"
    case 7: return "(only print)"
    case 8: return "(only screen)"
    case 9: return "(only all)"
    default: return nil
    }
}

private func formatCompiledCanonicalFeature(_ featCode: UInt8) -> Swift.String? {
    if featCode == CompiledQueryFormatMeta.featureInlineSize { return "inline-size" }
    if featCode == CompiledQueryFormatMeta.featureBlockSize { return "block-size" }
    guard let fid = GenericMQFeatureId(rawValue: featCode), fid != .none else { return nil }
    return MediaQueryFeaturesTable.canonicalFeatureName(for: fid)
}

private func formatCompiledConditionSpan(_ ops: Span<WebCore.MQ.CompiledQueryOp>) -> Swift.String {
    guard !ops.isEmpty else { return "" }
    var stack: [Swift.String] = []
    stack.reserveCapacity(ops.count)
    var pendingStyleCont: WebCore.MQ.CompiledQueryOp?
    for idx in ops.indices {
        let op = ops[idx]
        switch op.opcode {
        case CompiledQueryOpcode.styleDataContinuation:
            pendingStyleCont = op
        case CompiledQueryOpcode.styleCustomProperty:
            var pBuf = InlineArray<20, UInt8>(repeating: 0)
            var vBuf = InlineArray<20, UInt8>(repeating: 0)
            guard let lengths = unpackCompiledStyleBytes(mainOp: op, contOp: pendingStyleCont, propOut: &pBuf, valOut: &vBuf) else {
                return ""
            }
            pendingStyleCont = nil
            var pArr: [UInt8] = []
            pArr.reserveCapacity(lengths.propLen)
            for i in 0..<lengths.propLen { pArr.append(pBuf[i]) }
            let propStr = Swift.String(decoding: pArr, as: Unicode.UTF8.self)
            let isBool = (op.cmpAndUnit & 1) != 0
            let hasOuterStyleFn = (op.cmpAndUnit & 2) != 0
            let wraps = Int(op.cmpAndUnit >> 2)
            let interior: Swift.String
            if isBool {
                interior = propStr
            } else {
                var vArr: [UInt8] = []
                vArr.reserveCapacity(lengths.valLen)
                for i in 0..<lengths.valLen { vArr.append(vBuf[i]) }
                interior = propStr + ": " + Swift.String(decoding: vArr, as: Unicode.UTF8.self)
            }
            let base = hasOuterStyleFn ? ("style(" + interior + ")") : ("(" + interior + ")")
            stack.append(wrapFormattedQueryNode(base, wraps: wraps, fnWrapper: 0))
        case CompiledQueryOpcode.not:
            guard let child = stack.popLast() else { return "" }
            stack.append(wrapFormattedQueryNode("not " + child, wraps: Int(op.aux & 0x3F), fnWrapper: UInt8((op.aux >> 6) & 0x03)))
        case CompiledQueryOpcode.and, CompiledQueryOpcode.or:
            guard let rhs = stack.popLast(), let lhs = stack.popLast() else { return "" }
            let sep = (op.opcode == CompiledQueryOpcode.and) ? " and " : " or "
            stack.append(wrapFormattedQueryNode(lhs + sep + rhs, wraps: Int(op.aux & 0x3F), fnWrapper: UInt8((op.aux >> 6) & 0x03)))
        case CompiledQueryOpcode.rangeAnd:
            guard let rhs = stack.popLast(), let lhs = stack.popLast() else { return "" }
            stack.append(wrapFormattedQueryNode("(" + lhs + rhs + ")", wraps: Int(op.aux & 0x3F), fnWrapper: UInt8((op.aux >> 6) & 0x03)))
        case CompiledQueryOpcode.unknown:
            guard let base = formatCompiledGeneralEnclosed((op.aux >> 8) & 0x0F) else { return "" }
            stack.append(wrapFormattedQueryNode(base, wraps: Int(op.aux & 0x3F), fnWrapper: UInt8((op.aux >> 6) & 0x03)))
        default:
            stack.append(formatCompiledStandardLeaf(op))
        }
    }
    return stack.count == 1 ? stack[0] : ""
}

private func formatCompiledStandardLeaf(_ op: WebCore.MQ.CompiledQueryOp) -> Swift.String {
    let cmp = op.cmpAndUnit & 0x07
    if op.opcode == CompiledQueryOpcode.aspectRatio || op.opcode == CompiledQueryOpcode.deviceAspectRatio {
        let canonical = (op.opcode == CompiledQueryOpcode.aspectRatio) ? "aspect-ratio" : "device-aspect-ratio"
        let syntax = UInt8(op.aux & 0x07)
        let wraps = Int((op.aux >> 3) & 0x1F)
        let isCQ = (op.aux & (1 << 8)) != 0
        let fnWrap = UInt8((op.aux >> 9) & 0x03)
        let valStr: Swift.String
        if syntax == CompiledQueryFormatMeta.syntaxBoolean {
            valStr = ""
        } else {
            let numStr = isCQ ? cqSerializeNumber(op.value) : GenericMQSerializer.serializeNumber(op.value)
            valStr = numStr + " / " + Swift.String(op.reserved)
        }
        return formatCompiledFeatureNode(canonical: canonical, syntax: syntax, cmp: cmp, valStr: valStr, wraps: wraps, fnWrapper: fnWrap)
    }
    let featCode = UInt8(op.reserved & 0x3F)
    guard let canonical = formatCompiledCanonicalFeature(featCode) else { return "" }
    let syntax = UInt8((op.reserved >> 6) & 0x07)
    let origUnit = UInt8((op.reserved >> 9) & 0x3F)
    let wraps = Int((op.reserved >> 15) & 0x3F)
    let isCQ = (op.reserved & (1 << 21)) != 0
    let fnWrap = UInt8((op.reserved >> 22) & 0x03)
    let valStr: Swift.String
    if syntax == CompiledQueryFormatMeta.syntaxBoolean {
        valStr = ""
    } else if origUnit == CompiledQueryFormatMeta.origUnitIdent {
        valStr = MediaQueryKeywordTable.keywordText(forId: op.aux)
    } else {
        let numStr = isCQ ? cqSerializeNumber(op.value) : GenericMQSerializer.serializeNumber(op.value)
        valStr = numStr + formatCompiledUnitSuffix(origUnit)
    }
    return formatCompiledFeatureNode(canonical: canonical, syntax: syntax, cmp: cmp, valStr: valStr, wraps: wraps, fnWrapper: fnWrap)
}

private struct CompiledFormatBuf {
    var bytes = InlineArray<512, UInt8>(repeating: 0)
    var len: Int = 0
    var overflowed: Bool = false

    @inline(always)
    mutating func appendByte(_ b: UInt8) {
        guard len < 512 else { overflowed = true; return }
        bytes[len] = b
        len &+= 1
    }

    @inline(always)
    mutating func appendASCIIString(_ s: borrowing Swift.String) {
        let span = s.utf8Span.span
        let count = span.count
        guard len &+ count <= 512 else { overflowed = true; return }
        var i = 0
        while i < count {
            let b = span[i]
            if b >= 0x80 { overflowed = true; return }
            bytes[len &+ i] = b
            i &+= 1
        }
        len &+= count
    }

    @inline(always)
    mutating func appendASCIISuffix(_ s: borrowing Swift.String, dropFirst prefixCount: Int) {
        let span = s.utf8Span.span
        let count = span.count &- prefixCount
        guard count >= 0, len &+ count <= 512 else { overflowed = true; return }
        var i = 0
        while i < count {
            let b = span[prefixCount &+ i]
            if b >= 0x80 { overflowed = true; return }
            bytes[len &+ i] = b
            i &+= 1
        }
        len &+= count
    }

    @inline(always)
    mutating func appendSelfSlice(start: Int, count: Int) {
        guard len &+ count <= 512 else { overflowed = true; return }
        var i = 0
        while i < count {
            bytes[len &+ i] = bytes[start &+ i]
            i &+= 1
        }
        len &+= count
    }

    @inline(always)
    mutating func appendASCIIInline20(_ arr: borrowing InlineArray<20, UInt8>, count: Int) {
        guard len &+ count <= 512 else { overflowed = true; return }
        var i = 0
        while i < count {
            let b = arr[i]
            if b >= 0x80 { overflowed = true; return }
            bytes[len &+ i] = b
            i &+= 1
        }
        len &+= count
    }

    @inline(always)
    mutating func appendUInt64(_ value: UInt64) {
        var digits = InlineArray<20, UInt8>(repeating: 0)
        var n = value
        var count = 0
        repeat {
            digits[count] = 0x30 &+ UInt8(n % 10)
            n /= 10
            count &+= 1
        } while n > 0
        guard len &+ count <= 512 else { overflowed = true; return }
        var i = 0
        while i < count {
            bytes[len &+ i] = digits[count &- 1 &- i]
            i &+= 1
        }
        len &+= count
    }
}

extension CompiledFormatBuf {
    @inline(always)
    mutating func appendNumber(_ value: Double, isCQ: Bool) {
        if value == 0.0 {
            appendByte(0x30)
            return
        }
        if value.isFinite {
            let rounded = value.rounded(.towardZero)
            if rounded == value && Swift.abs(value) < 9_007_199_254_740_992.0 {
                let iv = Int64(rounded)
                if iv < 0 {
                    appendByte(0x2D)
                    appendUInt64(UInt64(bitPattern: -iv))
                } else {
                    appendUInt64(UInt64(iv))
                }
                return
            }
        }
        appendASCIIString(isCQ ? cqSerializeNumber(value) : GenericMQSerializer.serializeNumber(value))
    }

    @inline(always)
    mutating func appendWrapPrefix(wraps: Int, fnWrapper: UInt8) {
        guard wraps > 0 else { return }
        let outerParens = (fnWrapper == 1 || fnWrapper == 2) ? (wraps &- 1) : wraps
        var i = 0
        while i < outerParens {
            appendByte(0x28)
            i &+= 1
        }
        if fnWrapper == 1 {
            appendASCIIString("style(")
        } else if fnWrapper == 2 {
            appendASCIIString("scroll-state(")
        }
    }

    @inline(always)
    mutating func appendWrapSuffix(wraps: Int) {
        var i = 0
        while i < wraps {
            appendByte(0x29)
            i &+= 1
        }
    }
}

private enum CompiledFormatVal {
    case none
    case ratio(Double, UInt32, Bool)
    case ident(UInt16)
    case numberWithUnit(Double, UInt8, Bool)
}

@inline(always)
private func appendCompiledValFast(_ val: CompiledFormatVal, into buf: inout CompiledFormatBuf) {
    switch val {
    case .none:
        break
    case .ratio(let num, let den, let isCQ):
        buf.appendNumber(num, isCQ: isCQ)
        buf.appendASCIIString(" / ")
        buf.appendUInt64(UInt64(den))
    case .ident(let kwId):
        buf.appendASCIIString(MediaQueryKeywordTable.keywordText(forId: kwId))
    case .numberWithUnit(let num, let origUnit, let isCQ):
        buf.appendNumber(num, isCQ: isCQ)
        if origUnit != 0 {
            buf.appendASCIIString(formatCompiledUnitSuffix(origUnit))
        }
    }
}

@inline(always)
private func hasWebKitPrefix(_ s: borrowing Swift.String) -> Bool {
    let span = s.utf8Span.span
    return span.count >= 8
        && span[0] == 0x2D && span[1] == 0x77 && span[2] == 0x65 && span[3] == 0x62
        && span[4] == 0x6B && span[5] == 0x69 && span[6] == 0x74 && span[7] == 0x2D
}

@inline(always)
private func appendCompiledFeatureNodeFast(
    canonical: borrowing Swift.String,
    syntax: UInt8,
    cmp: UInt8,
    val: CompiledFormatVal,
    wraps: Int,
    fnWrapper: UInt8,
    into buf: inout CompiledFormatBuf
) {
    switch syntax {
    case CompiledQueryFormatMeta.syntaxBoolean:
        buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrapper)
        buf.appendByte(0x28)
        buf.appendASCIIString(canonical)
        buf.appendByte(0x29)
        buf.appendWrapSuffix(wraps: wraps)
    case CompiledQueryFormatMeta.syntaxPlainEqual:
        buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrapper)
        buf.appendByte(0x28)
        buf.appendASCIIString(canonical)
        buf.appendASCIIString(": ")
        appendCompiledValFast(val, into: &buf)
        buf.appendByte(0x29)
        buf.appendWrapSuffix(wraps: wraps)
    case CompiledQueryFormatMeta.syntaxPlainMin, CompiledQueryFormatMeta.syntaxPlainMax:
        let pfx = (syntax == CompiledQueryFormatMeta.syntaxPlainMin) ? "min-" : "max-"
        buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrapper)
        buf.appendByte(0x28)
        if hasWebKitPrefix(canonical) {
            buf.appendASCIIString("-webkit-")
            buf.appendASCIIString(pfx)
            buf.appendASCIISuffix(canonical, dropFirst: 8)
        } else {
            buf.appendASCIIString(pfx)
            buf.appendASCIIString(canonical)
        }
        buf.appendASCIIString(": ")
        appendCompiledValFast(val, into: &buf)
        buf.appendByte(0x29)
        buf.appendWrapSuffix(wraps: wraps)
    case CompiledQueryFormatMeta.syntaxRangeRight:
        buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrapper)
        buf.appendByte(0x28)
        buf.appendASCIIString(canonical)
        buf.appendASCIIString(formatCompiledRangeOp(cmp, flipped: false))
        appendCompiledValFast(val, into: &buf)
        buf.appendByte(0x29)
        buf.appendWrapSuffix(wraps: wraps)
    case CompiledQueryFormatMeta.syntaxRangeLeft:
        buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrapper)
        buf.appendByte(0x28)
        appendCompiledValFast(val, into: &buf)
        buf.appendASCIIString(formatCompiledRangeOp(cmp, flipped: true))
        buf.appendASCIIString(canonical)
        buf.appendByte(0x29)
        buf.appendWrapSuffix(wraps: wraps)
    case CompiledQueryFormatMeta.syntaxRange3Left:
        appendCompiledValFast(val, into: &buf)
        buf.appendASCIIString(formatCompiledRangeOp(cmp, flipped: true))
        buf.appendASCIIString(canonical)
    case CompiledQueryFormatMeta.syntaxRange3Right:
        buf.appendASCIIString(formatCompiledRangeOp(cmp, flipped: false))
        appendCompiledValFast(val, into: &buf)
    default:
        buf.overflowed = true
    }
}

@inline(always)
private func appendCompiledStandardLeafFast(
    _ op: WebCore.MQ.CompiledQueryOp,
    into buf: inout CompiledFormatBuf
) {
    let cmp = op.cmpAndUnit & 0x07
    if op.opcode == CompiledQueryOpcode.aspectRatio || op.opcode == CompiledQueryOpcode.deviceAspectRatio {
        let canonical = (op.opcode == CompiledQueryOpcode.aspectRatio) ? "aspect-ratio" : "device-aspect-ratio"
        let syntax = UInt8(op.aux & 0x07)
        let wraps = Int((op.aux >> 3) & 0x1F)
        let isCQ = (op.aux & (1 << 8)) != 0
        let fnWrap = UInt8((op.aux >> 9) & 0x03)
        let val: CompiledFormatVal =
            (syntax == CompiledQueryFormatMeta.syntaxBoolean)
            ? .none
            : .ratio(op.value, op.reserved, isCQ)
        appendCompiledFeatureNodeFast(
            canonical: canonical,
            syntax: syntax,
            cmp: cmp,
            val: val,
            wraps: wraps,
            fnWrapper: fnWrap,
            into: &buf
        )
        return
    }
    let featCode = UInt8(op.reserved & 0x3F)
    guard let canonical = formatCompiledCanonicalFeature(featCode) else {
        buf.overflowed = true
        return
    }
    let syntax = UInt8((op.reserved >> 6) & 0x07)
    let origUnit = UInt8((op.reserved >> 9) & 0x3F)
    let wraps = Int((op.reserved >> 15) & 0x3F)
    let isCQ = (op.reserved & (1 << 21)) != 0
    let fnWrap = UInt8((op.reserved >> 22) & 0x03)
    let val: CompiledFormatVal
    if syntax == CompiledQueryFormatMeta.syntaxBoolean {
        val = .none
    } else if origUnit == CompiledQueryFormatMeta.origUnitIdent {
        val = .ident(op.aux)
    } else {
        val = .numberWithUnit(op.value, origUnit, isCQ)
    }
    appendCompiledFeatureNodeFast(
        canonical: canonical,
        syntax: syntax,
        cmp: cmp,
        val: val,
        wraps: wraps,
        fnWrapper: fnWrap,
        into: &buf
    )
}

/// Returns `(start << 16) | len` on success, `0` for empty result, or `-1` if fallback is needed.
private func formatCompiledConditionFast(
    _ ops: Span<WebCore.MQ.CompiledQueryOp>,
    into buf: inout CompiledFormatBuf
) -> Int32 {
    guard !ops.isEmpty else { return 0 }
    var stackStart = InlineArray<16, UInt16>(repeating: 0)
    var stackLen = InlineArray<16, UInt16>(repeating: 0)
    var sp = 0
    var pendingStyleCont: WebCore.MQ.CompiledQueryOp?
    for idx in ops.indices {
        let op = ops[idx]
        switch op.opcode {
        case CompiledQueryOpcode.styleDataContinuation:
            pendingStyleCont = op
        case CompiledQueryOpcode.styleCustomProperty:
            guard sp < 16 else { return -1 }
            var pBuf = InlineArray<20, UInt8>(repeating: 0)
            var vBuf = InlineArray<20, UInt8>(repeating: 0)
            guard let lengths = unpackCompiledStyleBytes(mainOp: op, contOp: pendingStyleCont, propOut: &pBuf, valOut: &vBuf) else {
                return 0
            }
            pendingStyleCont = nil
            let start = buf.len
            let isBool = (op.cmpAndUnit & 1) != 0
            let hasOuterStyleFn = (op.cmpAndUnit & 2) != 0
            let wraps = Int(op.cmpAndUnit >> 2)
            buf.appendWrapPrefix(wraps: wraps, fnWrapper: 0)
            if hasOuterStyleFn {
                buf.appendASCIIString("style(")
            } else {
                buf.appendByte(0x28)
            }
            buf.appendASCIIInline20(pBuf, count: lengths.propLen)
            if !isBool {
                buf.appendASCIIString(": ")
                buf.appendASCIIInline20(vBuf, count: lengths.valLen)
            }
            buf.appendByte(0x29)
            buf.appendWrapSuffix(wraps: wraps)
            if buf.overflowed { return -1 }
            stackStart[sp] = UInt16(start)
            stackLen[sp] = UInt16(buf.len &- start)
            sp &+= 1
        case CompiledQueryOpcode.not:
            guard sp >= 1 else { return 0 }
            let childStart = Int(stackStart[sp &- 1])
            let childLen = Int(stackLen[sp &- 1])
            let start = buf.len
            let wraps = Int(op.aux & 0x3F)
            let fnWrap = UInt8((op.aux >> 6) & 0x03)
            buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrap)
            buf.appendASCIIString("not ")
            buf.appendSelfSlice(start: childStart, count: childLen)
            buf.appendWrapSuffix(wraps: wraps)
            if buf.overflowed { return -1 }
            stackStart[sp &- 1] = UInt16(start)
            stackLen[sp &- 1] = UInt16(buf.len &- start)
        case CompiledQueryOpcode.and, CompiledQueryOpcode.or:
            guard sp >= 2 else { return 0 }
            let rhsStart = Int(stackStart[sp &- 1])
            let rhsLen = Int(stackLen[sp &- 1])
            let lhsStart = Int(stackStart[sp &- 2])
            let lhsLen = Int(stackLen[sp &- 2])
            let start = buf.len
            let wraps = Int(op.aux & 0x3F)
            let fnWrap = UInt8((op.aux >> 6) & 0x03)
            buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrap)
            buf.appendSelfSlice(start: lhsStart, count: lhsLen)
            buf.appendASCIIString(op.opcode == CompiledQueryOpcode.and ? " and " : " or ")
            buf.appendSelfSlice(start: rhsStart, count: rhsLen)
            buf.appendWrapSuffix(wraps: wraps)
            if buf.overflowed { return -1 }
            stackStart[sp &- 2] = UInt16(start)
            stackLen[sp &- 2] = UInt16(buf.len &- start)
            sp &-= 1
        case CompiledQueryOpcode.rangeAnd:
            guard sp >= 2 else { return 0 }
            let rhsStart = Int(stackStart[sp &- 1])
            let rhsLen = Int(stackLen[sp &- 1])
            let lhsStart = Int(stackStart[sp &- 2])
            let lhsLen = Int(stackLen[sp &- 2])
            let start = buf.len
            let wraps = Int(op.aux & 0x3F)
            let fnWrap = UInt8((op.aux >> 6) & 0x03)
            buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrap)
            buf.appendByte(0x28)
            buf.appendSelfSlice(start: lhsStart, count: lhsLen)
            buf.appendSelfSlice(start: rhsStart, count: rhsLen)
            buf.appendByte(0x29)
            buf.appendWrapSuffix(wraps: wraps)
            if buf.overflowed { return -1 }
            stackStart[sp &- 2] = UInt16(start)
            stackLen[sp &- 2] = UInt16(buf.len &- start)
            sp &-= 1
        case CompiledQueryOpcode.unknown:
            guard sp < 16 else { return -1 }
            guard let base = formatCompiledGeneralEnclosed((op.aux >> 8) & 0x0F) else { return 0 }
            let start = buf.len
            let wraps = Int(op.aux & 0x3F)
            let fnWrap = UInt8((op.aux >> 6) & 0x03)
            buf.appendWrapPrefix(wraps: wraps, fnWrapper: fnWrap)
            buf.appendASCIIString(base)
            buf.appendWrapSuffix(wraps: wraps)
            if buf.overflowed { return -1 }
            stackStart[sp] = UInt16(start)
            stackLen[sp] = UInt16(buf.len &- start)
            sp &+= 1
        default:
            guard sp < 16 else { return -1 }
            let start = buf.len
            appendCompiledStandardLeafFast(op, into: &buf)
            if buf.overflowed { return -1 }
            stackStart[sp] = UInt16(start)
            stackLen[sp] = UInt16(buf.len &- start)
            sp &+= 1
        }
    }
    guard sp == 1 else { return 0 }
    let count = Int32(stackLen[0])
    if count == 0 { return 0 }
    return (Int32(stackStart[0]) << 16) | count
}

@inline(never)
private func formatCompiledConditionFallback(_ ops: Span<WebCore.MQ.CompiledQueryOp>) -> WTF.String {
    let text = formatCompiledConditionSpan(ops)
    if text.isEmpty {
        return WTF.String()
    }
    var utf8 = text.utf8Span
    if utf8.checkForASCII() {
        return WTF.String(WTF.latin1CharactersOfBytes(utf8.span))
    }
    let units = Array(text.utf16)
    return WTF.String(units.span)
}

/// Formats `compiledOps` lazily into canonical CSS condition text when `Condition::serializedText` is null.
///
/// `compiledOps` is owned by the calling C++ frame's `MQ::Condition::compiledOps` vector and stays allocated and
/// unmutated at its length for the synchronous call, and `MQ::CompiledQueryOp` consists solely of fixed-width scalar
/// fields with no invalid bit patterns.
/// FIXME: (rdar://186723514) Receive a Span directly once @_expose(Cxx) supports Span parameters.
@_expose(Cxx)
func cssSelectorFormatCompiledCondition(_ compiledOps: WebCore.MQ.CompiledQueryOpSpan) -> WTF.String {
    let ops = unsafe Span(_unsafeCxxSpan: compiledOps)
    var buf = CompiledFormatBuf()
    let packed = formatCompiledConditionFast(ops, into: &buf)
    if packed < 0 {
        return formatCompiledConditionFallback(ops)
    }
    if packed == 0 {
        return WTF.String()
    }
    let start = Int(packed >> 16)
    let count = Int(packed & 0xFFFF)
    return WTF.String(WTF.latin1CharactersOfBytes(buf.bytes.span.extracting(start..<(start &+ count))))
}
