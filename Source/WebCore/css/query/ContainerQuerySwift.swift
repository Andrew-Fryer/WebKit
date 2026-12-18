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
internal import WebCore_Private.Core.CSSSelectorDOMAccessors
internal import WebCore_Private.Core.CSSSelectorSwiftInterop
internal import WebCore_Private.Core.ContainerQuery
internal import WebCore_Private.Core.GenericMediaQueryTypes
internal import WebCore_Private.Core.Node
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

enum CQLogicalOperator: UInt8, Equatable {
    case andOp = 0
    case orOp = 1
    case notOp = 2
}

enum CQComparisonOperator: UInt8, Equatable {
    case lessThan = 0
    case lessThanOrEqual = 1
    case equal = 2
    case greaterThan = 3
    case greaterThanOrEqual = 4
    case none = 5
}

enum CQSyntax: UInt8, Equatable {
    case boolean = 0
    case plain = 1
    case range = 2
}

enum CQEvaluationResult: UInt8, Equatable {
    case falseResult = 0
    case trueResult = 1
    case unknown = 2
}

func cqToEvaluationResult(_ value: Bool) -> CQEvaluationResult {
    value ? .trueResult : .falseResult
}

func cqNegate(_ result: CQEvaluationResult) -> CQEvaluationResult {
    switch result {
    case .trueResult:
        .falseResult
    case .falseResult:
        .trueResult
    case .unknown:
        .unknown
    }
}

/// Range-bound combination matching `MQ::operator&(EvaluationResult, EvaluationResult)`:
/// an `unknown` bound makes the range `unknown` even if the other bound evaluated to `false`.
func cqCombineBounds(_ left: CQEvaluationResult, _ right: CQEvaluationResult) -> CQEvaluationResult {
    if left == .unknown || right == .unknown {
        return .unknown
    }
    if left == .trueResult && right == .trueResult {
        return .trueResult
    }
    return .falseResult
}

/// Kleene three-valued conjunction (`false` dominates `unknown`).
func cqKleeneAnd(_ left: CQEvaluationResult, _ right: CQEvaluationResult) -> CQEvaluationResult {
    if left == .falseResult || right == .falseResult {
        return .falseResult
    }
    if left == .unknown || right == .unknown {
        return .unknown
    }
    return .trueResult
}

/// Kleene three-valued disjunction (`true` dominates `unknown`).
func cqKleeneOr(_ left: CQEvaluationResult, _ right: CQEvaluationResult) -> CQEvaluationResult {
    if left == .trueResult || right == .trueResult {
        return .trueResult
    }
    if left == .unknown || right == .unknown {
        return .unknown
    }
    return .falseResult
}

func cqCompare<T: Comparable>(_ op: CQComparisonOperator, _ left: T, _ right: T) -> Bool {
    switch op {
    case .lessThan:
        left < right
    case .lessThanOrEqual:
        left <= right
    case .equal:
        left == right
    case .greaterThan:
        left > right
    case .greaterThanOrEqual:
        left >= right
    case .none:
        false
    }
}

/// Both comparisons of a three-operand range must point in the same direction and neither may be `=`.
func cqIsConsistentThreeWayComparison(_ first: CQComparisonOperator, _ second: CQComparisonOperator) -> Bool {
    let firstIsLess = (first == .lessThan || first == .lessThanOrEqual)
    let secondIsLess = (second == .lessThan || second == .lessThanOrEqual)
    let firstIsGreater = (first == .greaterThan || first == .greaterThanOrEqual)
    let secondIsGreater = (second == .greaterThan || second == .greaterThanOrEqual)
    return (firstIsLess && secondIsLess) || (firstIsGreater && secondIsGreater)
}

/// Axis bitmask matching `WebCore::CQ::Axis` bit-for-bit (`Block=1`, `Inline=2`, `Width=4`, `Height=8`).
struct CQAxisMask: OptionSet, Equatable {
    let rawValue: UInt8

    static let block = CQAxisMask(rawValue: 1 << 0)
    static let inline = CQAxisMask(rawValue: 1 << 1)
    static let width = CQAxisMask(rawValue: 1 << 2)
    static let height = CQAxisMask(rawValue: 1 << 3)

    static let horizontal: CQAxisMask = .width
    static let vertical: CQAxisMask = .height
}

struct CQContainerRequirements: Equatable {
    var sizeAxes: CQAxisMask = []
    var scrollState: Bool = false

    var needsSizeContainer: Bool {
        !sizeAxes.isEmpty
    }
}

enum CQContainsUnknownFeature: UInt8, Equatable {
    case no = 0
    case yes = 1
}

enum CQFeatureKind: UInt8, Equatable {
    case none = 0
    case width
    case height
    case inlineSize
    case blockSize
    case aspectRatio
    case orientation
    case style
    case scrollable
    case scrolled
    case stuck
    case snapped
}

enum CQSchemaSyntaxType: UInt8, Equatable {
    case discrete = 0
    case range = 1
}

enum CQSchemaValueType: UInt8, Equatable {
    case integer = 0
    case number = 1
    case length = 2
    case ratio = 3
    case resolution = 4
    case identifier = 5
    case customProperty = 6
}

struct CQFeatureSchema: Equatable, BitwiseCopyable {
    let kind: CQFeatureKind
    let syntaxType: CQSchemaSyntaxType
    let valueType: CQSchemaValueType

    func allowsKeyword(_ kw: Swift.String) -> Bool {
        switch kind {
        case .orientation:
            return kw == "portrait" || kw == "landscape"
        case .scrollable, .scrolled:
            switch kw {
            case "none", "top", "right", "bottom", "left", "block-start", "block-end",
                "inline-start", "inline-end", "block", "inline", "x", "y":
                return true
            default:
                return false
            }
        case .stuck:
            switch kw {
            case "none", "top", "right", "bottom", "left", "block-start", "block-end",
                "inline-start", "inline-end":
                return true
            default:
                return false
            }
        case .snapped:
            switch kw {
            case "none", "x", "y", "block", "inline", "both":
                return true
            default:
                return false
            }
        default:
            return false
        }
    }
}

func cqSizeSchema(forLowercaseName name: Swift.String) -> CQFeatureSchema? {
    let span = name.utf8Span.span
    switch span.count {
    case 5:
        if span[0] == 0x77 && span[1] == 0x69 && span[2] == 0x64 && span[3] == 0x74 && span[4] == 0x68 {
            return CQFeatureSchema(kind: .width, syntaxType: .range, valueType: .length)
        }
        return nil
    case 6:
        if span[0] == 0x68 && span[1] == 0x65 && span[2] == 0x69
            && span[3] == 0x67 && span[4] == 0x68 && span[5] == 0x74
        {
            return CQFeatureSchema(kind: .height, syntaxType: .range, valueType: .length)
        }
        return nil
    case 10:
        if name == "block-size" {
            return CQFeatureSchema(kind: .blockSize, syntaxType: .range, valueType: .length)
        }
        return nil
    case 11:
        if span[0] == 0x69 && name == "inline-size" {
            return CQFeatureSchema(kind: .inlineSize, syntaxType: .range, valueType: .length)
        }
        if span[0] == 0x6F && name == "orientation" {
            return CQFeatureSchema(kind: .orientation, syntaxType: .discrete, valueType: .identifier)
        }
        return nil
    case 12:
        if name == "aspect-ratio" {
            return CQFeatureSchema(kind: .aspectRatio, syntaxType: .range, valueType: .ratio)
        }
        return nil
    default:
        return nil
    }
}

func cqScrollStateSchema(forLowercaseName name: Swift.String) -> CQFeatureSchema? {
    let span = name.utf8Span.span
    switch span.count {
    case 5:
        return name == "stuck"
            ? CQFeatureSchema(kind: .stuck, syntaxType: .discrete, valueType: .identifier)
            : nil
    case 7:
        return name == "snapped"
            ? CQFeatureSchema(kind: .snapped, syntaxType: .discrete, valueType: .identifier)
            : nil
    case 8:
        return name == "scrolled"
            ? CQFeatureSchema(kind: .scrolled, syntaxType: .discrete, valueType: .identifier)
            : nil
    case 10:
        return name == "scrollable"
            ? CQFeatureSchema(kind: .scrollable, syntaxType: .discrete, valueType: .identifier)
            : nil
    default:
        return nil
    }
}

func cqIsScrollStateFeature(_ kind: CQFeatureKind) -> Bool {
    switch kind {
    case .scrollable,
        .scrolled,
        .stuck,
        .snapped:
        true
    default:
        false
    }
}

/// Required containment axes per `CQ::requiredAxesForFeature` (`ContainerQuery.cpp`).
func cqRequiredAxes(for kind: CQFeatureKind) -> CQAxisMask {
    switch kind {
    case .width:
        [.width]
    case .height:
        [.height]
    case .inlineSize:
        [.inline]
    case .blockSize:
        [.block]
    case .aspectRatio,
        .orientation:
        [.inline, .block]
    case .none,
        .style,
        .scrollable,
        .scrolled,
        .stuck,
        .snapped:
        []
    }
}

enum CQLengthUnit: Swift.String, Equatable {
    case px
    case cm
    case mm
    case q
    case `in`
    case pt
    case pc
    case em
    case rem
    case ex
    case rex
    case cap
    case rcap
    case ch
    case rch
    case ic
    case ric
    case lh
    case rlh
    case vw
    case vh
    case vi
    case vb
    case vmin
    case vmax
    case svw
    case svh
    case svi
    case svb
    case svmin
    case svmax
    case lvw
    case lvh
    case lvi
    case lvb
    case lvmin
    case lvmax
    case dvw
    case dvh
    case dvi
    case dvb
    case dvmin
    case dvmax
    case cqw
    case cqh
    case cqi
    case cqb
    case cqmin
    case cqmax

    init?(lowercaseUnit: Swift.String) {
        self.init(rawValue: lowercaseUnit)
    }
}

enum CQAngleUnit: Swift.String, Equatable {
    case deg
    case grad
    case rad
    case turn

    var canonicalDegreesFactor: Double {
        switch self {
        case .deg:
            1.0
        case .grad:
            0.9
        case .rad:
            180.0 / Double.pi
        case .turn:
            360.0
        }
    }
}

enum CQTimeUnit: Swift.String, Equatable {
    case s
    case ms

    var canonicalSecondsFactor: Double {
        switch self {
        case .s:
            1.0
        case .ms:
            0.001
        }
    }
}

enum CQFrequencyUnit: Swift.String, Equatable {
    case hz
    case khz

    var canonicalHertzFactor: Double {
        switch self {
        case .hz:
            1.0
        case .khz:
            1000.0
        }
    }
}

enum CQResolutionUnit: Swift.String, Equatable {
    case dppx
    case x
    case dpi
    case dpcm

    var canonicalDppxFactor: Double {
        switch self {
        case .dppx,
            .x:
            1.0
        case .dpi:
            1.0 / 96.0
        case .dpcm:
            2.54 / 96.0
        }
    }
}

indirect enum CQCalcExpr: Equatable {
    case number(Double, isInteger: Bool)
    case percentage(Double)
    case length(Double, CQLengthUnit)
    case angle(Double, CQAngleUnit)
    case time(Double, CQTimeUnit)
    case frequency(Double, CQFrequencyUnit)
    case resolution(Double, CQResolutionUnit)
    case constantPi
    case constantE
    case constantInfinity
    case constantNegativeInfinity
    case constantNaN
    case negate(CQCalcExpr)
    case add(CQCalcExpr, CQCalcExpr)
    case subtract(CQCalcExpr, CQCalcExpr)
    case multiply(CQCalcExpr, CQCalcExpr)
    case divide(CQCalcExpr, CQCalcExpr)
    case min([CQCalcExpr])
    case max([CQCalcExpr])
    case clamp(min: CQCalcExpr?, val: CQCalcExpr, max: CQCalcExpr?)
    case abs(CQCalcExpr)
    case sign(CQCalcExpr)
    case siblingIndex
    case siblingCount
}

enum CQRatioPart: Equatable {
    case number(Double)
    case calc(CQCalcExpr)
}

struct CQRatioValue: Equatable {
    let numerator: CQRatioPart
    let denominator: CQRatioPart
}

enum CQToken: Equatable {
    case whitespace(Swift.String)
    case ident(Swift.String)
    case function(Swift.String)
    case atKeyword(Swift.String)
    case hash(Swift.String, isId: Bool)
    case string(Swift.String)
    case badString
    case url(Swift.String)
    case badUrl
    case delim(Character)
    case number(value: Double, isInteger: Bool, repr: Swift.String)
    case percentage(value: Double, repr: Swift.String)
    case dimension(value: Double, isInteger: Bool, unit: Swift.String, repr: Swift.String)
    case colon
    case semicolon
    case comma
    case leftParen
    case rightParen
    case leftBracket
    case rightBracket
    case leftBrace
    case rightBrace

    var isWhitespace: Bool {
        if case .whitespace = self {
            return true
        }
        return false
    }
}

struct CQCustomPropertyValue: Equatable {
    let propertyName: Swift.String
    let tokens: [CQToken]
    let cssText: Swift.String
    let cssWideKeyword: Swift.String?
    let hasSubstitutionFunction: Bool
    let isGuaranteedInvalid: Bool
}

indirect enum CQValue: Equatable {
    case keyword(Swift.String)
    case integer(Int, calc: CQCalcExpr?)
    case number(Double, calc: CQCalcExpr?)
    case length(Double, CQLengthUnit, calc: CQCalcExpr?)
    case resolution(Double, CQResolutionUnit, calc: CQCalcExpr?)
    case ratio(CQRatioValue)
    case customProperty(CQCustomPropertyValue)
}

struct CQComparison: Equatable {
    let op: CQComparisonOperator
    let value: CQValue
}

struct CQFeature: Equatable {
    var name: Swift.String
    var syntax: CQSyntax
    var functionName: Swift.String?
    var leftComparison: CQComparison?
    var rightComparison: CQComparison?
    var subject: CQValue?
    var schemaKind: CQFeatureKind
}

struct CQGeneralEnclosed: Equatable {
    let name: Swift.String
    let text: Swift.String
}

indirect enum CQQueryInParens: Equatable {
    case condition(CQCondition)
    case feature(CQFeature)
    case generalEnclosed(CQGeneralEnclosed)
}

struct CQCondition: Equatable {
    var logicalOperator: CQLogicalOperator = .andOp
    var queries: [CQQueryInParens] = []
    var functionName: Swift.String?

    var isEmpty: Bool {
        queries.isEmpty && functionName == nil
    }
}

struct CQContainerCondition: Equatable {
    var name: Swift.String
    var condition: CQCondition
    var requirements: CQContainerRequirements
    var containsUnknownFeature: CQContainsUnknownFeature
}

@inline(always)
func cqIsCustomPropertyName(_ name: Swift.String) -> Bool {
    let span = name.utf8Span.span
    return span.count > 2 && span[0] == 0x2D && span[1] == 0x2D
}

func cqAsciiLowercase(_ text: Swift.String) -> Swift.String {
    let span = text.utf8Span.span
    var hasUpper = false
    for i in span.indices where span[i] >= 0x41 && span[i] <= 0x5A {
        hasUpper = true
        break
    }
    if !hasUpper {
        return text
    }
    var bytes: [UInt8] = []
    bytes.reserveCapacity(span.count)
    for i in span.indices {
        let b = span[i]
        bytes.append((b >= 0x41 && b <= 0x5A) ? (b &+ 0x20) : b)
    }
    return Swift.String(decoding: bytes, as: Unicode.UTF8.self)
}

@inline(always)
func cqEqualLettersIgnoringASCIICase(_ value: Swift.String, _ lowercaseLiteral: Swift.String) -> Bool {
    let lhs = value.utf8Span.span
    let rhs = lowercaseLiteral.utf8Span.span
    guard lhs.count == rhs.count else {
        return false
    }
    for i in lhs.indices {
        let b = lhs[i]
        let lowered = (b >= 0x41 && b <= 0x5A) ? (b &+ 0x20) : b
        if lowered != rhs[i] {
            return false
        }
    }
    return true
}

/// Returns the referenced `--name` when `tokens` (ignoring outer whitespace) is a single bare `<custom-property-name>`.
func cqBareCustomPropertyName(_ tokens: ArraySlice<CQToken>) -> Swift.String? {
    var start = tokens.startIndex
    var end = tokens.endIndex
    while start < end && tokens[start].isWhitespace {
        start += 1
    }
    while end > start && tokens[end - 1].isWhitespace {
        end -= 1
    }
    guard end - start == 1 else {
        return nil
    }
    if case .ident(let ident) = tokens[start], cqIsCustomPropertyName(ident) {
        return ident
    }
    return nil
}

/// Traverses every leaf feature in `condition` per `MQ::traverseFeatures` (`GenericMediaQueryTypes.h`).
func cqTraverseFeatures(_ condition: CQCondition, _ visitor: (CQFeature) -> Void) {
    for item in condition.queries {
        switch item {
        case .condition(let child):
            cqTraverseFeatures(child, visitor)
        case .feature(let feature):
            visitor(feature)
        case .generalEnclosed:
            visitor(
                CQFeature(
                    name: "",
                    syntax: .boolean,
                    functionName: nil,
                    leftComparison: nil,
                    rightComparison: nil,
                    subject: nil,
                    schemaKind: .none
                )
            )
        }
    }
}

/// Computes `CQContainerRequirements` and `CQContainsUnknownFeature` for a parsed `CQCondition`.
func cqAnalyzeCondition(_ condition: CQCondition) -> (CQContainerRequirements, CQContainsUnknownFeature) {
    var requirements = CQContainerRequirements()
    var unknown: CQContainsUnknownFeature = .no
    cqTraverseFeatures(condition) { feature in
        requirements.sizeAxes.formUnion(cqRequiredAxes(for: feature.schemaKind))
        if cqIsScrollStateFeature(feature.schemaKind) {
            requirements.scrollState = true
        }
        if feature.schemaKind == .none {
            unknown = .yes
        }
    }
    return (requirements, unknown)
}

@inline(always)
private func cqIsHexByte(_ b: UInt8) -> Bool {
    (b >= 0x30 && b <= 0x39) || (b >= 0x41 && b <= 0x46) || (b >= 0x61 && b <= 0x66)
}

@inline(always)
private func cqHexByteValue(_ b: UInt8) -> UInt32 {
    if b >= 0x30 && b <= 0x39 { return UInt32(b - 0x30) }
    if b >= 0x41 && b <= 0x46 { return UInt32(b - 0x41 + 10) }
    return UInt32(b - 0x61 + 10)
}

@inline(always)
private func cqIsIdentStartByte(_ b: UInt8) -> Bool {
    (b >= 0x41 && b <= 0x5A) || (b >= 0x61 && b <= 0x7A) || b == 0x5F || b >= 0x80
}

@inline(always)
private func cqIsIdentByte(_ b: UInt8) -> Bool {
    cqIsIdentStartByte(b) || (b >= 0x30 && b <= 0x39) || b == 0x2D
}

@inline(always)
private func cqIsWhitespaceByte(_ b: UInt8) -> Bool {
    b == 0x20 || b == 0x09 || b == 0x0A || b == 0x0C || b == 0x0D
}

@inline(always)
private func cqIsNewlineByte(_ b: UInt8) -> Bool {
    b == 0x0A || b == 0x0C || b == 0x0D
}

@inline(always)
private func cqAppendUTF8Scalar(_ scalar: UnicodeScalar, into out: inout [UInt8]) {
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
private func cqExactPow10(_ exp: Int) -> Double {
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

private struct CQUTF8ChunkIterator: IteratorProtocol {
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

@inline(always)
private func cqSliceUTF8(_ bytes: Span<UInt8>, _ start: Int, _ end: Int) -> Swift.String {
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

private func cqConsumeUTF8Scalar(_ bytes: Span<UInt8>, _ index: inout Int) -> UnicodeScalar {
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
    let rem = min(4, bytes.count - index)
    var iter = CQUTF8ChunkIterator(
        b0: b0,
        b1: rem > 1 ? bytes[index + 1] : 0,
        b2: rem > 2 ? bytes[index + 2] : 0,
        b3: rem > 3 ? bytes[index + 3] : 0,
        len: UInt8(rem)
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

private func cqConsumeEscape(_ bytes: Span<UInt8>, _ index: inout Int) -> UnicodeScalar {
    guard index < bytes.count else {
        return "\u{FFFD}"
    }
    let first = bytes[index]
    if cqIsHexByte(first) {
        var codePoint: UInt32 = 0
        var count = 0
        while index < bytes.count && count < 6 && cqIsHexByte(bytes[index]) {
            codePoint = (codePoint << 4) | cqHexByteValue(bytes[index])
            index += 1
            count += 1
        }
        if index < bytes.count && cqIsWhitespaceByte(bytes[index]) {
            if bytes[index] == 0x0D && index + 1 < bytes.count && bytes[index + 1] == 0x0A {
                index += 2
            } else {
                index += 1
            }
        }
        if codePoint == 0 || codePoint > 0x10_FFFF || (codePoint >= 0xD800 && codePoint <= 0xDFFF) {
            return "\u{FFFD}"
        }
        return UnicodeScalar(codePoint) ?? "\u{FFFD}"
    }
    return cqConsumeUTF8Scalar(bytes, &index)
}

private func cqWouldStartIdent(_ bytes: Span<UInt8>, at pos: Int) -> Bool {
    guard pos < bytes.count else {
        return false
    }
    let first = bytes[pos]
    if first == 0x2D {
        guard pos + 1 < bytes.count else {
            return false
        }
        let second = bytes[pos + 1]
        if second == 0x2D || cqIsIdentStartByte(second) {
            return true
        }
        if second == 0x5C && pos + 2 < bytes.count && !cqIsNewlineByte(bytes[pos + 2]) {
            return true
        }
        return false
    }
    if cqIsIdentStartByte(first) {
        return true
    }
    if first == 0x5C && pos + 1 < bytes.count && !cqIsNewlineByte(bytes[pos + 1]) {
        return true
    }
    return false
}

private func cqConsumeIdentSequence(_ bytes: Span<UInt8>, _ index: inout Int) -> Swift.String {
    let start = index
    while index < bytes.count && cqIsIdentByte(bytes[index]) {
        index += 1
    }
    if index >= bytes.count || bytes[index] != 0x5C
        || index + 1 >= bytes.count || cqIsNewlineByte(bytes[index + 1])
    {
        return cqSliceUTF8(bytes, start, index)
    }
    var out: [UInt8] = []
    out.reserveCapacity(min(bytes.count - start, 64))
    for k in start..<index {
        out.append(bytes[k])
    }
    while index < bytes.count {
        let b = bytes[index]
        if cqIsIdentByte(b) {
            cqAppendUTF8Scalar(cqConsumeUTF8Scalar(bytes, &index), into: &out)
        } else if b == 0x5C && index + 1 < bytes.count && !cqIsNewlineByte(bytes[index + 1]) {
            index += 1
            cqAppendUTF8Scalar(cqConsumeEscape(bytes, &index), into: &out)
        } else {
            break
        }
    }
    return Swift.String(decoding: out, as: Unicode.UTF8.self)
}

private func cqWouldStartNumber(_ bytes: Span<UInt8>, at pos: Int) -> Bool {
    guard pos < bytes.count else {
        return false
    }
    let ch = bytes[pos]
    if ch == 0x2B || ch == 0x2D {
        guard pos + 1 < bytes.count else {
            return false
        }
        let second = bytes[pos + 1]
        if second >= 0x30 && second <= 0x39 {
            return true
        }
        if second == 0x2E && pos + 2 < bytes.count && bytes[pos + 2] >= 0x30 && bytes[pos + 2] <= 0x39 {
            return true
        }
        return false
    }
    if ch == 0x2E {
        return pos + 1 < bytes.count && bytes[pos + 1] >= 0x30 && bytes[pos + 1] <= 0x39
    }
    return ch >= 0x30 && ch <= 0x39
}

func cqTokenize(_ input: Swift.String) -> [CQToken] {
    cqTokenizeWithSpans(input.utf8Span.span).tokens
}

func cqTokenizeWithSpans(
    _ bytes: Span<UInt8>
) -> (tokens: [CQToken], spans: [(start: Int, end: Int)]) {
    let est = max(8, bytes.count >> 2)
    var tokens: [CQToken] = []
    tokens.reserveCapacity(est)
    var spans: [(start: Int, end: Int)] = []
    spans.reserveCapacity(est)
    var index = 0
    while index < bytes.count {
        let ch = bytes[index]
        if ch == 0x2F && index + 1 < bytes.count && bytes[index + 1] == 0x2A {
            index += 2
            while index < bytes.count {
                if bytes[index] == 0x2A && index + 1 < bytes.count && bytes[index + 1] == 0x2F {
                    index += 2
                    break
                }
                index += 1
            }
            continue
        }
        let tokStart = index
        let prevCount = tokens.count
        defer {
            if tokens.count > prevCount {
                spans.append((start: tokStart, end: index))
            }
        }
        if cqIsWhitespaceByte(ch) {
            if ch == 0x20 && (index + 1 >= bytes.count || !cqIsWhitespaceByte(bytes[index + 1])) {
                index += 1
                tokens.append(.whitespace(" "))
                continue
            }
            var wsBytes: [UInt8] = []
            wsBytes.reserveCapacity(8)
            while index < bytes.count && cqIsWhitespaceByte(bytes[index]) {
                let s = bytes[index]
                if s == 0x0D {
                    wsBytes.append(0x0A)
                    if index + 1 < bytes.count && bytes[index + 1] == 0x0A {
                        index += 2
                    } else {
                        index += 1
                    }
                } else if cqIsNewlineByte(s) {
                    wsBytes.append(0x0A)
                    index += 1
                } else {
                    wsBytes.append(0x20)
                    index += 1
                }
            }
            tokens.append(.whitespace(Swift.String(decoding: wsBytes, as: Unicode.UTF8.self)))
            continue
        }
        if ch == 0x22 || ch == 0x27 {
            let quote = ch
            index += 1
            var out: [UInt8] = []
            out.reserveCapacity(min(bytes.count - index, 32))
            var isBad = false
            while index < bytes.count {
                let c = bytes[index]
                if c == quote {
                    index += 1
                    break
                }
                if cqIsNewlineByte(c) {
                    isBad = true
                    break
                }
                if c == 0x5C {
                    index += 1
                    if index >= bytes.count {
                        break
                    }
                    if cqIsNewlineByte(bytes[index]) {
                        if bytes[index] == 0x0D && index + 1 < bytes.count && bytes[index + 1] == 0x0A {
                            index += 2
                        } else {
                            index += 1
                        }
                    } else {
                        cqAppendUTF8Scalar(cqConsumeEscape(bytes, &index), into: &out)
                    }
                } else {
                    cqAppendUTF8Scalar(cqConsumeUTF8Scalar(bytes, &index), into: &out)
                }
            }
            tokens.append(isBad ? .badString : .string(Swift.String(decoding: out, as: Unicode.UTF8.self)))
            continue
        }
        if cqWouldStartNumber(bytes, at: index) {
            let start = index
            var isInt = true
            var isNegative = false
            if bytes[index] == 0x2B || bytes[index] == 0x2D {
                isNegative = (bytes[index] == 0x2D)
                index += 1
            }
            var mantissa: UInt64 = 0
            var sigDigits = 0
            var fracDigits = 0
            var overflowDigits = false
            while index < bytes.count && bytes[index] >= 0x30 && bytes[index] <= 0x39 {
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
            if index + 1 < bytes.count && bytes[index] == 0x2E
                && bytes[index + 1] >= 0x30 && bytes[index + 1] <= 0x39
            {
                isInt = false
                index += 1
                while index < bytes.count && bytes[index] >= 0x30 && bytes[index] <= 0x39 {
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
            if index < bytes.count && (bytes[index] == 0x65 || bytes[index] == 0x45) {
                var expPos = index + 1
                if expPos < bytes.count && (bytes[expPos] == 0x2B || bytes[expPos] == 0x2D) {
                    expPos += 1
                }
                if expPos < bytes.count && bytes[expPos] >= 0x30 && bytes[expPos] <= 0x39 {
                    isInt = false
                    hasExponent = true
                    index = expPos
                    while index < bytes.count && bytes[index] >= 0x30 && bytes[index] <= 0x39 {
                        index += 1
                    }
                }
            }
            let repr = cqSliceUTF8(bytes, start, index)
            let numVal: Double
            if !overflowDigits && !hasExponent && fracDigits <= 15 {
                var v = Double(mantissa)
                if fracDigits > 0 {
                    v /= cqExactPow10(fracDigits)
                }
                if isNegative {
                    v = -v
                }
                numVal = v
            } else {
                numVal = Double(repr) ?? 0.0
            }
            if index < bytes.count && bytes[index] == 0x25 {
                index += 1
                tokens.append(.percentage(value: numVal, repr: repr))
            } else if cqWouldStartIdent(bytes, at: index) {
                let unit = cqConsumeIdentSequence(bytes, &index)
                tokens.append(.dimension(value: numVal, isInteger: isInt, unit: unit, repr: repr))
            } else {
                tokens.append(.number(value: numVal, isInteger: isInt, repr: repr))
            }
            continue
        }
        if cqWouldStartIdent(bytes, at: index) {
            let ident = cqConsumeIdentSequence(bytes, &index)
            if index < bytes.count && bytes[index] == 0x28 {
                index += 1
                tokens.append(.function(ident))
            } else {
                tokens.append(.ident(ident))
            }
            continue
        }
        if ch == 0x23 {
            if index + 1 < bytes.count
                && (cqIsIdentByte(bytes[index + 1])
                    || (bytes[index + 1] == 0x5C && index + 2 < bytes.count && !cqIsNewlineByte(bytes[index + 2])))
            {
                let isId = cqWouldStartIdent(bytes, at: index + 1)
                index += 1
                let name = cqConsumeIdentSequence(bytes, &index)
                tokens.append(.hash(name, isId: isId))
                continue
            }
        }
        if ch == 0x40 && cqWouldStartIdent(bytes, at: index + 1) {
            index += 1
            let name = cqConsumeIdentSequence(bytes, &index)
            tokens.append(.atKeyword(name))
            continue
        }
        switch ch {
        case 0x3A:
            index += 1
            tokens.append(.colon)
        case 0x3B:
            index += 1
            tokens.append(.semicolon)
        case 0x2C:
            index += 1
            tokens.append(.comma)
        case 0x28:
            index += 1
            tokens.append(.leftParen)
        case 0x29:
            index += 1
            tokens.append(.rightParen)
        case 0x5B:
            index += 1
            tokens.append(.leftBracket)
        case 0x5D:
            index += 1
            tokens.append(.rightBracket)
        case 0x7B:
            index += 1
            tokens.append(.leftBrace)
        case 0x7D:
            index += 1
            tokens.append(.rightBrace)
        default:
            let scalar = cqConsumeUTF8Scalar(bytes, &index)
            tokens.append(.delim(Character(scalar)))
        }
    }
    return (tokens, spans)
}

/// Cursor over a slice of `CQToken` matching `WebCore::CSSParserTokenRange`.
struct CQTokenCursor {
    let tokens: [CQToken]
    let source: Swift.String
    let spans: [(start: Int, end: Int)]
    var index: Int
    var end: Int

    init(
        _ tokens: [CQToken],
        start: Int = 0,
        end: Int? = nil,
        source: Swift.String = "",
        spans: [(start: Int, end: Int)] = []
    ) {
        self.tokens = tokens
        self.source = source
        self.spans = spans
        self.index = start
        self.end = end ?? tokens.count
    }

    init(source input: Swift.String) {
        let tokenized = cqTokenizeWithSpans(input.utf8Span.span)
        self.tokens = tokenized.tokens
        self.source = input
        self.spans = tokenized.spans
        self.index = 0
        self.end = tokenized.tokens.count
    }

    var atEnd: Bool {
        index >= end
    }

    var slice: ArraySlice<CQToken> {
        tokens[index..<end]
    }

    func rawSourceSlice() -> Swift.String {
        guard index < end else {
            return ""
        }
        let sourceBytes = source.utf8Span.span
        if spans.count == tokens.count && !sourceBytes.isEmpty {
            let startOffset = spans[index].start
            var endOffset = spans[end - 1].end
            if tokens[end - 1] == .delim("\\") {
                guard endOffset < sourceBytes.count && sourceBytes[endOffset] == 0x0A else {
                    return cqSliceUTF8(sourceBytes, startOffset, endOffset) + "\n"
                }
                endOffset += 1
            }
            return cqSliceUTF8(sourceBytes, startOffset, endOffset)
        }
        return cqSerializeTokens(slice)
    }

    func peek() -> CQToken? {
        index < end ? tokens[index] : nil
    }

    mutating func consume() -> CQToken? {
        guard index < end else {
            return nil
        }
        let tok = tokens[index]
        index += 1
        return tok
    }

    mutating func consumeWhitespace() {
        while index < end && tokens[index].isWhitespace {
            index += 1
        }
    }

    mutating func consumeIncludingWhitespace() -> CQToken? {
        let tok = consume()
        consumeWhitespace()
        return tok
    }

    mutating func trimTrailingWhitespace() {
        while end > index && tokens[end - 1].isWhitespace {
            end -= 1
        }
    }

    mutating func consumeAll() {
        index = end
    }

    mutating func consumeBlock() -> CQTokenCursor {
        guard let open = consume() else {
            return CQTokenCursor(tokens, start: index, end: index, source: source, spans: spans)
        }
        let expectedClose: CQToken
        switch open {
        case .leftParen,
            .function:
            expectedClose = .rightParen
        case .leftBracket:
            expectedClose = .rightBracket
        case .leftBrace:
            expectedClose = .rightBrace
        default:
            return CQTokenCursor(tokens, start: index, end: index, source: source, spans: spans)
        }
        let innerStart = index
        var stack: [CQToken] = []
        stack.reserveCapacity(8)
        stack.append(expectedClose)
        while index < end {
            let current = tokens[index]
            index += 1
            if current == stack[stack.count - 1] {
                stack.removeLast()
                if stack.isEmpty {
                    return CQTokenCursor(
                        tokens,
                        start: innerStart,
                        end: index - 1,
                        source: source,
                        spans: spans
                    )
                }
            } else {
                switch current {
                case .leftParen,
                    .function:
                    stack.append(.rightParen)
                case .leftBracket:
                    stack.append(.rightBracket)
                case .leftBrace:
                    stack.append(.rightBrace)
                default:
                    break
                }
            }
        }
        return CQTokenCursor(tokens, start: innerStart, end: end, source: source, spans: spans)
    }

    mutating func consumeComponentValue() {
        guard let tok = peek() else {
            return
        }
        switch tok {
        case .leftParen,
            .function,
            .leftBracket,
            .leftBrace:
            _ = consumeBlock()
        default:
            _ = consume()
        }
    }

    mutating func consumeAnyValue() -> Bool {
        var stack: [CQToken] = []
        stack.reserveCapacity(8)
        while let tok = consume() {
            switch tok {
            case .badString,
                .badUrl:
                return false
            case .leftParen,
                .function:
                stack.append(.rightParen)
            case .leftBracket:
                stack.append(.rightBracket)
            case .leftBrace:
                stack.append(.rightBrace)
            case .rightParen,
                .rightBracket,
                .rightBrace:
                guard let expected = stack.last, expected == tok else {
                    return false
                }
                stack.removeLast()
            default:
                break
            }
        }
        return true
    }

    mutating func consumeTrailingImportantAndWhitespace() {
        trimTrailingWhitespace()
        guard end > index else {
            return
        }
        if case .ident(let lastIdent) = tokens[end - 1], cqEqualLettersIgnoringASCIICase(lastIdent, "important") {
            var bangPos = end - 1
            while bangPos > index && tokens[bangPos - 1].isWhitespace {
                bangPos -= 1
            }
            if bangPos > index, tokens[bangPos - 1] == .delim("!") {
                end = bangPos - 1
                trimTrailingWhitespace()
            }
        }
    }
}

func cqSerializeIdentifier(_ ident: Swift.String, into output: inout Swift.String, skipStartChecks: Bool = false) {
    let span = ident.utf8Span.span
    guard !span.isEmpty else {
        return
    }
    output.reserveCapacity(output.utf8Span.span.count + span.count + 4)
    if skipStartChecks || (span.count >= 2 && span[0] == 0x2D && span[1] == 0x2D) {
        var simple = true
        let checkStart = skipStartChecks ? 0 : 2
        for i in checkStart..<span.count {
            let b = span[i]
            let ok =
                (b >= 0x61 && b <= 0x7A)
                || (b >= 0x41 && b <= 0x5A)
                || (b >= 0x30 && b <= 0x39)
                || b == 0x2D
                || b == 0x5F
            if !ok {
                simple = false
                break
            }
        }
        if simple {
            output.append(ident)
            return
        }
        if !skipStartChecks {
            output.append("--")
        }
        let scalars = ident.unicodeScalars
        let start = skipStartChecks ? scalars.startIndex : scalars.index(scalars.startIndex, offsetBy: 2)
        for scalar in scalars[start...] {
            let v = scalar.value
            if v == 0 {
                output.unicodeScalars.append(UnicodeScalar(0xFFFD) ?? " ")
            } else if v <= 0x1F || v == 0x7F {
                output.append("\\\(Swift.String(v, radix: 16)) ")
            } else if v >= 0x80 || cqIsIdentByte(UInt8(truncatingIfNeeded: v)) {
                output.unicodeScalars.append(scalar)
            } else {
                output.append("\\")
                output.unicodeScalars.append(scalar)
            }
        }
        return
    }
    if span.count == 1 && span[0] == 0x2D {
        output.append("\\-")
        return
    }
    var simpleASCII = true
    let b0 = span[0]
    if b0 >= 0x30 && b0 <= 0x39 {
        simpleASCII = false
    } else if b0 == 0x2D && span.count >= 2 && span[1] >= 0x30 && span[1] <= 0x39 {
        simpleASCII = false
    } else {
        for i in 0..<span.count {
            let b = span[i]
            let ok =
                (b >= 0x61 && b <= 0x7A)
                || (b >= 0x41 && b <= 0x5A)
                || (b >= 0x30 && b <= 0x39)
                || b == 0x2D
                || b == 0x5F
            if !ok {
                simpleASCII = false
                break
            }
        }
    }
    if simpleASCII {
        output.append(ident)
        return
    }
    let scalars = Array(ident.unicodeScalars)
    for (idx, scalar) in scalars.enumerated() {
        let v = scalar.value
        if v == 0 {
            output.unicodeScalars.append(UnicodeScalar(0xFFFD) ?? " ")
        } else if v <= 0x1F || v == 0x7F {
            output.append("\\\(Swift.String(v, radix: 16)) ")
        } else if idx == 0 && v >= 0x30 && v <= 0x39 {
            output.append("\\\(Swift.String(v, radix: 16)) ")
        } else if idx == 1 && scalars[0] == "-" && v >= 0x30 && v <= 0x39 {
            output.append("\\\(Swift.String(v, radix: 16)) ")
        } else if idx == 0 && scalar == "-" {
            output.append("-")
        } else if v >= 0x80 || cqIsIdentByte(UInt8(truncatingIfNeeded: v)) {
            output.unicodeScalars.append(scalar)
        } else {
            output.append("\\")
            output.unicodeScalars.append(scalar)
        }
    }
}

func cqSerializeString(_ value: Swift.String, into output: inout Swift.String) {
    output.reserveCapacity(output.utf8Span.span.count + value.utf8Span.span.count + 4)
    output.append("\"")
    for scalar in value.unicodeScalars {
        let v = scalar.value
        if v == 0 {
            output.unicodeScalars.append(UnicodeScalar(0xFFFD) ?? " ")
        } else if v <= 0x1F || v == 0x7F {
            output.append("\\\(Swift.String(v, radix: 16)) ")
        } else if scalar == "\"" || scalar == "\\" {
            output.append("\\")
            output.unicodeScalars.append(scalar)
        } else {
            output.unicodeScalars.append(scalar)
        }
    }
    output.append("\"")
}

func cqSerializeNumber(_ value: Double) -> Swift.String {
    if value == 0.0 {
        return "0"
    }
    if value.isFinite {
        let rounded = value.rounded(.towardZero)
        if rounded == value && abs(value) < 9_007_199_254_740_992.0 {
            return Swift.String(Int64(rounded))
        }
    }
    var text = Swift.String(value)
    if text.hasSuffix(".0") {
        text.removeLast(2)
    }
    return text
}

private func cqTokensNeedSeparator(_ prev: CQToken, _ next: CQToken) -> Bool {
    switch prev {
    case .ident:
        switch next {
        case .ident,
            .function,
            .url,
            .badUrl,
            .number,
            .percentage,
            .dimension,
            .leftParen,
            .delim("-"):
            return true
        default:
            return false
        }
    case .atKeyword,
        .hash,
        .dimension:
        switch next {
        case .ident,
            .function,
            .url,
            .badUrl,
            .number,
            .percentage,
            .dimension,
            .delim("-"):
            return true
        default:
            return false
        }
    case .number:
        switch next {
        case .ident,
            .function,
            .url,
            .badUrl,
            .number,
            .percentage,
            .dimension,
            .delim("%"):
            return true
        default:
            return false
        }
    case .delim("#"),
        .delim("-"):
        switch next {
        case .ident,
            .function,
            .url,
            .badUrl,
            .number,
            .percentage,
            .dimension,
            .delim("-"):
            return true
        default:
            return false
        }
    case .delim("@"):
        switch next {
        case .ident,
            .function,
            .url,
            .badUrl,
            .delim("-"):
            return true
        default:
            return false
        }
    case .delim("."),
        .delim("+"):
        switch next {
        case .number,
            .percentage,
            .dimension:
            return true
        default:
            return false
        }
    case .delim("/"):
        if case .delim("*") = next {
            return true
        }
        return false
    default:
        return false
    }
}

/// Serializes `slice` matching `CSSParserTokenRange::serialize(SerializationMode::CustomProperty)`.
func cqSerializeTokens(_ slice: ArraySlice<CQToken>) -> Swift.String {
    let array = Array(slice)
    var out = ""
    out.reserveCapacity(array.count * 6)
    for i in array.indices {
        let tok = array[i]
        switch tok {
        case .whitespace(let ws):
            out.append(ws)
        case .ident(let s):
            cqSerializeIdentifier(s, into: &out)
        case .function(let fn):
            cqSerializeIdentifier(fn, into: &out)
            out.append("(")
        case .atKeyword(let s):
            out.append("@")
            cqSerializeIdentifier(s, into: &out)
        case .hash(let s, let isId):
            out.append("#")
            cqSerializeIdentifier(s, into: &out, skipStartChecks: !isId)
        case .string(let s):
            cqSerializeString(s, into: &out)
        case .badString,
            .badUrl:
            break
        case .url(let s):
            out.append("url(")
            cqSerializeString(s, into: &out)
            out.append(")")
        case .delim(let ch):
            if ch == "\\" {
                out.append("\\\n")
            } else {
                out.append(ch)
            }
        case .number(_, _, let repr):
            out.append(repr)
        case .percentage(_, let repr):
            out.append(repr)
            out.append("%")
        case .dimension(_, _, let unit, let repr):
            out.append(repr)
            cqSerializeIdentifier(unit, into: &out)
        case .colon:
            out.append(":")
        case .semicolon:
            out.append(";")
        case .comma:
            out.append(",")
        case .leftParen:
            out.append("(")
        case .rightParen:
            out.append(")")
        case .leftBracket:
            out.append("[")
        case .rightBracket:
            out.append("]")
        case .leftBrace:
            out.append("{")
        case .rightBrace:
            out.append("}")
        }
        if !tok.isWhitespace && i + 1 < array.count && !array[i + 1].isWhitespace {
            if cqTokensNeedSeparator(tok, array[i + 1]) {
                out.append("/**/")
            }
        }
    }
    return out
}

func cqSerializeCalc(_ expr: CQCalcExpr, topLevel: Bool, grouping: Bool = false) -> Swift.String {
    let inner: Swift.String
    switch expr {
    case .number(let n, _):
        inner = cqSerializeNumber(n)
    case .percentage(let p):
        inner = "\(cqSerializeNumber(p))%"
    case .length(let v, let u):
        inner = "\(cqSerializeNumber(v))\(u.rawValue)"
    case .angle(let v, let u):
        inner = "\(cqSerializeNumber(v))\(u.rawValue)"
    case .time(let v, let u):
        inner = "\(cqSerializeNumber(v))\(u.rawValue)"
    case .frequency(let v, let u):
        inner = "\(cqSerializeNumber(v))\(u.rawValue)"
    case .resolution(let v, let u):
        let unitText = (u == .x) ? "dppx" : u.rawValue
        inner = "\(cqSerializeNumber(v))\(unitText)"
    case .constantPi:
        inner = "pi"
    case .constantE:
        inner = "e"
    case .constantInfinity:
        inner = "infinity"
    case .constantNegativeInfinity:
        inner = "-infinity"
    case .constantNaN:
        inner = "NaN"
    case .negate(let sub):
        let s = "-1 * \(cqSerializeCalc(sub, topLevel: false, grouping: true))"
        inner = grouping ? "(\(s))" : s
    case .add(let a, let b):
        let s = "\(cqSerializeCalc(a, topLevel: false, grouping: false)) + \(cqSerializeCalc(b, topLevel: false, grouping: true))"
        inner = grouping ? "(\(s))" : s
    case .subtract(let a, let b):
        let s = "\(cqSerializeCalc(a, topLevel: false, grouping: false)) - \(cqSerializeCalc(b, topLevel: false, grouping: true))"
        inner = grouping ? "(\(s))" : s
    case .multiply(let a, let b):
        let s = "\(cqSerializeCalc(a, topLevel: false, grouping: true)) * \(cqSerializeCalc(b, topLevel: false, grouping: true))"
        inner = grouping ? "(\(s))" : s
    case .divide(let a, let b):
        let s = "\(cqSerializeCalc(a, topLevel: false, grouping: true)) / \(cqSerializeCalc(b, topLevel: false, grouping: true))"
        inner = grouping ? "(\(s))" : s
    case .min(let args):
        return "min(\(args.map { cqSerializeCalc($0, topLevel: false, grouping: false) }.joined(separator: ", ")))"
    case .max(let args):
        return "max(\(args.map { cqSerializeCalc($0, topLevel: false, grouping: false) }.joined(separator: ", ")))"
    case .clamp(let lo, let val, let hi):
        let a = lo.map { cqSerializeCalc($0, topLevel: false, grouping: false) } ?? "none"
        let b = cqSerializeCalc(val, topLevel: false, grouping: false)
        let c = hi.map { cqSerializeCalc($0, topLevel: false, grouping: false) } ?? "none"
        return "clamp(\(a), \(b), \(c))"
    case .abs(let sub):
        return "abs(\(cqSerializeCalc(sub, topLevel: false, grouping: false)))"
    case .sign(let sub):
        return "sign(\(cqSerializeCalc(sub, topLevel: false, grouping: false)))"
    case .siblingIndex:
        return "sibling-index()"
    case .siblingCount:
        return "sibling-count()"
    }
    return topLevel ? "calc(\(inner))" : inner
}

private func cqSerializeRatioPart(_ part: CQRatioPart) -> Swift.String {
    switch part {
    case .number(let v):
        cqSerializeNumber(v)
    case .calc(let expr):
        cqSerializeCalc(expr, topLevel: true)
    }
}

func cqSerializeValue(_ value: CQValue, into output: inout Swift.String) {
    switch value {
    case .keyword(let kw):
        cqSerializeIdentifier(kw, into: &output)
    case .integer(let n, let calc):
        if let calc {
            output.append(cqSerializeCalc(calc, topLevel: true))
        } else {
            output.append(Swift.String(n))
        }
    case .number(let n, let calc):
        if let calc {
            output.append(cqSerializeCalc(calc, topLevel: true))
        } else {
            output.append(cqSerializeNumber(n))
        }
    case .length(let n, let unit, let calc):
        if let calc {
            output.append(cqSerializeCalc(calc, topLevel: true))
        } else {
            output.append(cqSerializeNumber(n))
            output.append(unit.rawValue)
        }
    case .resolution(let n, let unit, let calc):
        if let calc {
            output.append(cqSerializeCalc(calc, topLevel: true))
        } else {
            let unitText = (unit == .x) ? "dppx" : unit.rawValue
            output.append(cqSerializeNumber(n))
            output.append(unitText)
        }
    case .ratio(let ratio):
        output.append(cqSerializeRatioPart(ratio.numerator))
        output.append(" / ")
        output.append(cqSerializeRatioPart(ratio.denominator))
    case .customProperty(let cp):
        output.append(cp.cssText)
    }
}

private func cqSerializeRangeOperator(_ op: CQComparisonOperator, into output: inout Swift.String) {
    output.append(" ")
    switch op {
    case .lessThan:
        output.append("<")
    case .lessThanOrEqual:
        output.append("<=")
    case .equal:
        output.append("=")
    case .greaterThan:
        output.append(">")
    case .greaterThanOrEqual:
        output.append(">=")
    case .none:
        break
    }
    output.append(" ")
}

func cqSerializeFeature(_ feature: CQFeature, into output: inout Swift.String) {
    switch feature.syntax {
    case .boolean:
        cqSerializeIdentifier(feature.name, into: &output)
    case .plain:
        guard let right = feature.rightComparison else {
            cqSerializeIdentifier(feature.name, into: &output)
            return
        }
        var baseName = feature.name
        if right.op != .equal && baseName.hasPrefix("-webkit-") {
            output.append("-webkit-")
            baseName = Swift.String(baseName.dropFirst(8))
        }
        switch right.op {
        case .lessThanOrEqual:
            output.append("max-")
        case .greaterThanOrEqual:
            output.append("min-")
        case .equal,
            .lessThan,
            .greaterThan,
            .none:
            break
        }
        cqSerializeIdentifier(baseName, into: &output)
        output.append(": ")
        cqSerializeValue(right.value, into: &output)
    case .range:
        if let left = feature.leftComparison {
            cqSerializeValue(left.value, into: &output)
            cqSerializeRangeOperator(left.op, into: &output)
        }
        if let subject = feature.subject {
            cqSerializeValue(subject, into: &output)
        } else {
            cqSerializeIdentifier(feature.name, into: &output)
        }
        if let right = feature.rightComparison {
            cqSerializeRangeOperator(right.op, into: &output)
            cqSerializeValue(right.value, into: &output)
        }
    }
}

func cqSerializeQueryInParens(_ queryInParens: CQQueryInParens, into output: inout Swift.String) {
    switch queryInParens {
    case .condition(let cond):
        if let fn = cond.functionName {
            output.append(fn)
        }
        output.append("(")
        cqSerializeCondition(cond, into: &output)
        output.append(")")
    case .feature(let feature):
        if let fn = feature.functionName {
            output.append(fn)
        }
        output.append("(")
        cqSerializeFeature(feature, into: &output)
        output.append(")")
    case .generalEnclosed(let enclosed):
        output.append(enclosed.name)
        output.append("(")
        output.append(enclosed.text)
        output.append(")")
    }
}

func cqSerializeCondition(_ condition: CQCondition, into output: inout Swift.String) {
    output.reserveCapacity(output.utf8Span.span.count + condition.queries.count * 24)
    if condition.queries.count == 1 && condition.logicalOperator == .notOp {
        output.append("not ")
        cqSerializeQueryInParens(condition.queries[0], into: &output)
        return
    }
    let sep = (condition.logicalOperator == .andOp) ? " and " : " or "
    for (idx, item) in condition.queries.enumerated() {
        if idx > 0 {
            output.append(sep)
        }
        cqSerializeQueryInParens(item, into: &output)
    }
}

private enum CQCalcDimensionKind: Equatable {
    case number(isInteger: Bool)
    case percentage
    case length
    case lengthPercentage
    case angle
    case time
    case frequency
    case resolution
}

private func cqCombineAdditiveKind(_ lhs: CQCalcDimensionKind, _ rhs: CQCalcDimensionKind) -> CQCalcDimensionKind? {
    switch (lhs, rhs) {
    case (.number(let a), .number(let b)):
        return .number(isInteger: a && b)
    case (.percentage, .percentage):
        return .percentage
    case (.length, .length):
        return .length
    case (.length, .percentage),
        (.percentage, .length),
        (.lengthPercentage, .length),
        (.length, .lengthPercentage),
        (.lengthPercentage, .percentage),
        (.percentage, .lengthPercentage),
        (.lengthPercentage, .lengthPercentage):
        return .lengthPercentage
    case (.angle, .angle):
        return .angle
    case (.time, .time):
        return .time
    case (.frequency, .frequency):
        return .frequency
    case (.resolution, .resolution):
        return .resolution
    default:
        return nil
    }
}

private func cqCalcDimensionKind(_ expr: CQCalcExpr) -> CQCalcDimensionKind? {
    switch expr {
    case .number(_, let isInt):
        return .number(isInteger: isInt)
    case .percentage:
        return .percentage
    case .length:
        return .length
    case .angle:
        return .angle
    case .time:
        return .time
    case .frequency:
        return .frequency
    case .resolution:
        return .resolution
    case .constantPi,
        .constantE,
        .constantInfinity,
        .constantNegativeInfinity,
        .constantNaN:
        return .number(isInteger: false)
    case .siblingIndex,
        .siblingCount:
        return .number(isInteger: true)
    case .negate(let sub),
        .abs(let sub):
        return cqCalcDimensionKind(sub)
    case .sign(let sub):
        guard cqCalcDimensionKind(sub) != nil else {
            return nil
        }
        return .number(isInteger: false)
    case .add(let a, let b),
        .subtract(let a, let b):
        guard let ka = cqCalcDimensionKind(a), let kb = cqCalcDimensionKind(b) else {
            return nil
        }
        return cqCombineAdditiveKind(ka, kb)
    case .multiply(let a, let b):
        guard let ka = cqCalcDimensionKind(a), let kb = cqCalcDimensionKind(b) else {
            return nil
        }
        if case .number(let ia) = ka, case .number(let ib) = kb {
            return .number(isInteger: ia && ib)
        }
        if case .number = ka {
            return kb
        }
        if case .number = kb {
            return ka
        }
        return nil
    case .divide(let a, let b):
        guard let ka = cqCalcDimensionKind(a), let kb = cqCalcDimensionKind(b) else {
            return nil
        }
        guard case .number = kb else {
            return nil
        }
        if case .number = ka {
            return .number(isInteger: false)
        }
        return ka
    case .min(let list),
        .max(let list):
        guard let first = list.first, var acc = cqCalcDimensionKind(first) else {
            return nil
        }
        for item in list.dropFirst() {
            guard let next = cqCalcDimensionKind(item), let merged = cqCombineAdditiveKind(acc, next) else {
                return nil
            }
            acc = merged
        }
        return acc
    case .clamp(let lo, let val, let hi):
        guard var acc = cqCalcDimensionKind(val) else {
            return nil
        }
        if let lo {
            guard let kLo = cqCalcDimensionKind(lo), let merged = cqCombineAdditiveKind(kLo, acc) else {
                return nil
            }
            acc = merged
        }
        if let hi {
            guard let kHi = cqCalcDimensionKind(hi), let merged = cqCombineAdditiveKind(acc, kHi) else {
                return nil
            }
            acc = merged
        }
        return acc
    }
}

private func cqParseDimensionCalcAtom(_ value: Double, _ unit: Swift.String) -> CQCalcExpr? {
    let lower = cqAsciiLowercase(unit)
    if let lenUnit = CQLengthUnit(lowercaseUnit: lower) {
        return .length(value, lenUnit)
    }
    if let angUnit = CQAngleUnit(rawValue: lower) {
        return .angle(value, angUnit)
    }
    if let timeUnit = CQTimeUnit(rawValue: lower) {
        return .time(value, timeUnit)
    }
    if let freqUnit = CQFrequencyUnit(rawValue: lower) {
        return .frequency(value, freqUnit)
    }
    if let resUnit = CQResolutionUnit(rawValue: lower) {
        return .resolution(value, resUnit)
    }
    return nil
}

private func cqConsumeCalcSum(_ cursor: inout CQTokenCursor, treeCountingAllowed: Bool) -> CQCalcExpr? {
    let start = cursor.index
    guard var lhs = cqConsumeCalcProduct(&cursor, treeCountingAllowed: treeCountingAllowed) else {
        return nil
    }
    while true {
        cursor.consumeWhitespace()
        guard let tok = cursor.peek(), tok == .delim("+") || tok == .delim("-") else {
            break
        }
        guard cursor.index > start && cursor.tokens[cursor.index - 1].isWhitespace else {
            return nil
        }
        let isMinus = (tok == .delim("-"))
        _ = cursor.consume()
        guard let after = cursor.peek(), after.isWhitespace else {
            return nil
        }
        cursor.consumeWhitespace()
        guard let rhs = cqConsumeCalcProduct(&cursor, treeCountingAllowed: treeCountingAllowed) else {
            return nil
        }
        lhs = isMinus ? .subtract(lhs, rhs) : .add(lhs, rhs)
    }
    return lhs
}

private func cqConsumeCalcProduct(_ cursor: inout CQTokenCursor, treeCountingAllowed: Bool) -> CQCalcExpr? {
    guard var lhs = cqConsumeCalcPrimary(&cursor, treeCountingAllowed: treeCountingAllowed) else {
        return nil
    }
    while true {
        cursor.consumeWhitespace()
        guard let tok = cursor.peek() else {
            break
        }
        if tok == .delim("*") {
            _ = cursor.consumeIncludingWhitespace()
            guard let rhs = cqConsumeCalcPrimary(&cursor, treeCountingAllowed: treeCountingAllowed) else {
                return nil
            }
            lhs = .multiply(lhs, rhs)
        } else if tok == .delim("/") {
            _ = cursor.consumeIncludingWhitespace()
            guard let rhs = cqConsumeCalcPrimary(&cursor, treeCountingAllowed: treeCountingAllowed) else {
                return nil
            }
            lhs = .divide(lhs, rhs)
        } else {
            break
        }
    }
    return lhs
}

private func cqConsumeCommaSeparatedCalcArgs(
    _ block: inout CQTokenCursor,
    treeCountingAllowed: Bool
) -> [CQCalcExpr]? {
    block.consumeWhitespace()
    guard !block.atEnd else {
        return nil
    }
    var args: [CQCalcExpr] = []
    args.reserveCapacity(4)
    while true {
        block.consumeWhitespace()
        guard let expr = cqConsumeCalcSum(&block, treeCountingAllowed: treeCountingAllowed) else {
            return nil
        }
        args.append(expr)
        block.consumeWhitespace()
        if block.atEnd {
            break
        }
        guard block.peek() == .comma else {
            return nil
        }
        _ = block.consumeIncludingWhitespace()
    }
    return args
}

private func cqConsumeMathFunction(
    _ fnName: Swift.String,
    _ block: inout CQTokenCursor,
    treeCountingAllowed: Bool
) -> CQCalcExpr? {
    let lower = cqAsciiLowercase(fnName)
    switch lower {
    case "calc", "-webkit-calc":
        block.consumeWhitespace()
        guard let expr = cqConsumeCalcSum(&block, treeCountingAllowed: treeCountingAllowed) else {
            return nil
        }
        block.consumeWhitespace()
        return block.atEnd ? expr : nil
    case "min":
        guard let args = cqConsumeCommaSeparatedCalcArgs(&block, treeCountingAllowed: treeCountingAllowed),
            !args.isEmpty
        else {
            return nil
        }
        return .min(args)
    case "max":
        guard let args = cqConsumeCommaSeparatedCalcArgs(&block, treeCountingAllowed: treeCountingAllowed),
            !args.isEmpty
        else {
            return nil
        }
        return .max(args)
    case "clamp":
        func consumeBound(_ cursor: inout CQTokenCursor) -> (bound: CQCalcExpr?, ok: Bool) {
            cursor.consumeWhitespace()
            if case .ident(let ident) = cursor.peek(), cqEqualLettersIgnoringASCIICase(ident, "none") {
                _ = cursor.consumeIncludingWhitespace()
                return (nil, true)
            }
            guard let parsed = cqConsumeCalcSum(&cursor, treeCountingAllowed: treeCountingAllowed) else {
                return (nil, false)
            }
            return (parsed, true)
        }
        let lo = consumeBound(&block)
        guard lo.ok else {
            return nil
        }
        block.consumeWhitespace()
        guard block.peek() == .comma else {
            return nil
        }
        _ = block.consumeIncludingWhitespace()
        guard let val = cqConsumeCalcSum(&block, treeCountingAllowed: treeCountingAllowed) else {
            return nil
        }
        block.consumeWhitespace()
        guard block.peek() == .comma else {
            return nil
        }
        _ = block.consumeIncludingWhitespace()
        let hi = consumeBound(&block)
        guard hi.ok else {
            return nil
        }
        block.consumeWhitespace()
        return block.atEnd ? .clamp(min: lo.bound, val: val, max: hi.bound) : nil
    case "abs":
        block.consumeWhitespace()
        guard let expr = cqConsumeCalcSum(&block, treeCountingAllowed: treeCountingAllowed) else {
            return nil
        }
        block.consumeWhitespace()
        return block.atEnd ? .abs(expr) : nil
    case "sign":
        block.consumeWhitespace()
        guard let expr = cqConsumeCalcSum(&block, treeCountingAllowed: treeCountingAllowed) else {
            return nil
        }
        block.consumeWhitespace()
        return block.atEnd ? .sign(expr) : nil
    case "sibling-index":
        guard treeCountingAllowed else {
            return nil
        }
        block.consumeWhitespace()
        return block.atEnd ? .siblingIndex : nil
    case "sibling-count":
        guard treeCountingAllowed else {
            return nil
        }
        block.consumeWhitespace()
        return block.atEnd ? .siblingCount : nil
    default:
        return nil
    }
}

private func cqConsumeCalcPrimary(_ cursor: inout CQTokenCursor, treeCountingAllowed: Bool) -> CQCalcExpr? {
    cursor.consumeWhitespace()
    guard let tok = cursor.peek() else {
        return nil
    }
    switch tok {
    case .number(let val, let isInt, _):
        _ = cursor.consumeIncludingWhitespace()
        return .number(val, isInteger: isInt)
    case .percentage(let val, _):
        _ = cursor.consumeIncludingWhitespace()
        return .percentage(val)
    case .dimension(let val, _, let unit, _):
        guard let atom = cqParseDimensionCalcAtom(val, unit) else {
            return nil
        }
        _ = cursor.consumeIncludingWhitespace()
        return atom
    case .ident(let ident):
        let lower = cqAsciiLowercase(ident)
        _ = cursor.consumeIncludingWhitespace()
        switch lower {
        case "pi":
            return .constantPi
        case "e":
            return .constantE
        case "infinity":
            return .constantInfinity
        case "-infinity":
            return .constantNegativeInfinity
        case "nan":
            return .constantNaN
        default:
            return nil
        }
    case .leftParen:
        var inner = cursor.consumeBlock()
        cursor.consumeWhitespace()
        inner.consumeWhitespace()
        guard let sub = cqConsumeCalcSum(&inner, treeCountingAllowed: treeCountingAllowed) else {
            return nil
        }
        inner.consumeWhitespace()
        return inner.atEnd ? sub : nil
    case .function(let fnName):
        var inner = cursor.consumeBlock()
        cursor.consumeWhitespace()
        return cqConsumeMathFunction(fnName, &inner, treeCountingAllowed: treeCountingAllowed)
    default:
        return nil
    }
}

private func cqCanonicalPixelsFactor(_ unit: CQLengthUnit) -> Double? {
    switch unit {
    case .px: return 1.0
    case .cm: return 96.0 / 2.54
    case .mm: return 96.0 / 25.4
    case .q: return 96.0 / 101.6
    case .in: return 96.0
    case .pt: return 96.0 / 72.0
    case .pc: return 96.0 / 6.0
    default: return nil
    }
}

private func cqNumericIdentity(_ expr: CQCalcExpr) -> (Int, Swift.String)? {
    switch expr {
    case .number: return (0, "#")
    case .percentage: return (1, "%")
    case .length(_, let u): return (2, u.rawValue)
    case .angle(_, let u): return (2, u.rawValue)
    case .time(_, let u): return (2, u.rawValue)
    case .frequency(_, let u): return (2, u.rawValue)
    case .resolution(_, let u): return (2, u.rawValue)
    default: return nil
    }
}

@inline(always)
private func cqMinWithSignedZero(_ a: Double, _ b: Double) -> Double {
    if a == b {
        return a.sign == .minus ? a : b
    }
    return b < a ? b : a
}

@inline(always)
private func cqMaxWithSignedZero(_ a: Double, _ b: Double) -> Double {
    if a == b {
        return a.sign == .minus ? b : a
    }
    return a < b ? b : a
}

@inline(always)
private func cqCalcMin(_ a: Double, _ b: Double) -> Double {
    if a.isNaN {
        return a
    }
    if b.isNaN {
        return b
    }
    return cqMinWithSignedZero(a, b)
}

@inline(always)
private func cqCalcMax(_ a: Double, _ b: Double) -> Double {
    if a.isNaN {
        return a
    }
    if b.isNaN {
        return b
    }
    return cqMaxWithSignedZero(a, b)
}

private func cqNumericScalar(_ expr: CQCalcExpr) -> Double? {
    switch expr {
    case .number(let v, _),
        .percentage(let v),
        .length(let v, _),
        .angle(let v, _),
        .time(let v, _),
        .frequency(let v, _),
        .resolution(let v, _):
        return v
    default:
        return nil
    }
}

private func cqWithNumericScalar(_ expr: CQCalcExpr, _ newValue: Double) -> CQCalcExpr {
    switch expr {
    case .number(_, let isInt): return .number(newValue, isInteger: isInt)
    case .percentage: return .percentage(newValue)
    case .length(_, let u): return .length(newValue, u)
    case .angle(_, let u): return .angle(newValue, u)
    case .time(_, let u): return .time(newValue, u)
    case .frequency(_, let u): return .frequency(newValue, u)
    case .resolution(_, let u): return .resolution(newValue, u)
    default: return expr
    }
}

private func cqMergeExtremaLeaf(_ lhs: CQCalcExpr, _ rhs: CQCalcExpr, isMin: Bool) -> CQCalcExpr? {
    guard let idA = cqNumericIdentity(lhs), let idB = cqNumericIdentity(rhs), idA == idB,
        let va = cqNumericScalar(lhs), let vb = cqNumericScalar(rhs)
    else {
        return nil
    }
    let combined = isMin ? cqCalcMin(va, vb) : cqCalcMax(va, vb)
    if case .number(_, let ia) = lhs, case .number(_, let ib) = rhs {
        return .number(combined, isInteger: ia && ib)
    }
    return cqWithNumericScalar(lhs, combined)
}

private func cqScaleNumericLeaf(_ expr: CQCalcExpr, by factor: Double, factorIsInt: Bool) -> CQCalcExpr? {
    switch expr {
    case .number(let v, let isInt): return .number(v * factor, isInteger: isInt && factorIsInt)
    case .percentage(let v): return .percentage(v * factor)
    case .length(let v, let u): return .length(v * factor, u)
    case .angle(let v, let u): return .angle(v * factor, u)
    case .time(let v, let u): return .time(v * factor, u)
    case .frequency(let v, let u): return .frequency(v * factor, u)
    case .resolution(let v, let u): return .resolution(v * factor, u)
    default: return nil
    }
}

private func cqAddMatchingLeaf(_ lhs: CQCalcExpr, _ rhs: CQCalcExpr) -> CQCalcExpr? {
    switch (lhs, rhs) {
    case (.number(let a, let ia), .number(let b, let ib)): return .number(a + b, isInteger: ia && ib)
    case (.percentage(let a), .percentage(let b)): return .percentage(a + b)
    case (.length(let a, let ua), .length(let b, let ub)) where ua == ub: return .length(a + b, ua)
    case (.angle(let a, let ua), .angle(let b, let ub)) where ua == ub: return .angle(a + b, ua)
    case (.time(let a, let ua), .time(let b, let ub)) where ua == ub: return .time(a + b, ua)
    case (.frequency(let a, let ua), .frequency(let b, let ub)) where ua == ub: return .frequency(a + b, ua)
    case (.resolution(let a, let ua), .resolution(let b, let ub)) where ua == ub: return .resolution(a + b, ua)
    default: return nil
    }
}

private func cqPositiveMagnitudeIfNegativeLeaf(_ expr: CQCalcExpr) -> CQCalcExpr? {
    switch expr {
    case .number(let v, let isInt) where v < 0: return .number(-v, isInteger: isInt)
    case .percentage(let v) where v < 0: return .percentage(-v)
    case .length(let v, let u) where v < 0: return .length(-v, u)
    case .angle(let v, let u) where v < 0: return .angle(-v, u)
    case .time(let v, let u) where v < 0: return .time(-v, u)
    case .frequency(let v, let u) where v < 0: return .frequency(-v, u)
    case .resolution(let v, let u) where v < 0: return .resolution(-v, u)
    default: return nil
    }
}

private func cqCollectAdditiveTerms(_ expr: CQCalcExpr, negated: Bool, into out: inout [CQCalcExpr]) {
    switch expr {
    case .add(let a, let b):
        cqCollectAdditiveTerms(a, negated: negated, into: &out)
        cqCollectAdditiveTerms(b, negated: negated, into: &out)
    case .subtract(let a, let b):
        cqCollectAdditiveTerms(a, negated: negated, into: &out)
        cqCollectAdditiveTerms(b, negated: !negated, into: &out)
    case .negate(let sub):
        cqCollectAdditiveTerms(sub, negated: !negated, into: &out)
    default:
        let s = cqSimplifyCalc(expr)
        if negated {
            if let neg = cqScaleNumericLeaf(s, by: -1.0, factorIsInt: true) {
                out.append(neg)
            } else {
                out.append(.negate(s))
            }
        } else {
            out.append(s)
        }
    }
}

private func cqSimplifyCalc(_ expr: CQCalcExpr) -> CQCalcExpr {
    switch expr {
    case .number, .percentage, .siblingIndex, .siblingCount:
        return expr
    case .length(let v, let u):
        if let f = cqCanonicalPixelsFactor(u) {
            return .length(v * f, .px)
        }
        return expr
    case .angle(let v, let u):
        return .angle(v * u.canonicalDegreesFactor, .deg)
    case .time(let v, let u):
        return .time(v * u.canonicalSecondsFactor, .s)
    case .frequency(let v, let u):
        return .frequency(v * u.canonicalHertzFactor, .hz)
    case .resolution(let v, let u):
        return .resolution(v * u.canonicalDppxFactor, .dppx)
    case .constantPi:
        return .number(Double.pi, isInteger: false)
    case .constantE:
        return .number(2.718281828459045, isInteger: false)
    case .constantInfinity:
        return .number(.infinity, isInteger: false)
    case .constantNegativeInfinity:
        return .number(-.infinity, isInteger: false)
    case .constantNaN:
        return .number(.nan, isInteger: false)
    case .negate(let sub):
        let s = cqSimplifyCalc(sub)
        if let neg = cqScaleNumericLeaf(s, by: -1.0, factorIsInt: true) {
            return neg
        }
        if case .negate(let inner) = s {
            return inner
        }
        return .negate(s)
    case .add, .subtract:
        var terms: [CQCalcExpr] = []
        cqCollectAdditiveTerms(expr, negated: false, into: &terms)
        var merged: [CQCalcExpr] = []
        merged.reserveCapacity(terms.count)
        for term in terms {
            if let id = cqNumericIdentity(term),
                let idx = merged.firstIndex(where: {
                    guard let existing = cqNumericIdentity($0) else { return false }
                    return existing == id
                }),
                let combined = cqAddMatchingLeaf(merged[idx], term)
            {
                merged[idx] = combined
            } else {
                merged.append(term)
            }
        }
        if merged.count == 1 {
            return merged[0]
        }
        let sorted = merged.enumerated()
            .sorted { lhs, rhs in
                let ka = cqNumericIdentity(lhs.element) ?? (3, "")
                let kb = cqNumericIdentity(rhs.element) ?? (3, "")
                if ka != kb { return ka < kb }
                return lhs.offset < rhs.offset
            }
            .map(\.element)
        var acc = sorted[0]
        for term in sorted.dropFirst() {
            if case .negate(let pos) = term {
                acc = .subtract(acc, pos)
            } else if let pos = cqPositiveMagnitudeIfNegativeLeaf(term) {
                acc = .subtract(acc, pos)
            } else {
                acc = .add(acc, term)
            }
        }
        return acc
    case .multiply(let a, let b):
        let sa = cqSimplifyCalc(a)
        let sb = cqSimplifyCalc(b)
        if case .number(let fa, let ia) = sa, let scaled = cqScaleNumericLeaf(sb, by: fa, factorIsInt: ia) {
            return scaled
        }
        if case .number(let fb, let ib) = sb, let scaled = cqScaleNumericLeaf(sa, by: fb, factorIsInt: ib) {
            return scaled
        }
        return .multiply(sa, sb)
    case .divide(let a, let b):
        let sa = cqSimplifyCalc(a)
        let sb = cqSimplifyCalc(b)
        if case .number(let fb, _) = sb, let scaled = cqScaleNumericLeaf(sa, by: 1.0 / fb, factorIsInt: false) {
            return scaled
        }
        return .divide(sa, sb)
    case .min(let args), .max(let args):
        let isMin: Bool
        if case .min = expr {
            isMin = true
        } else {
            isMin = false
        }
        let simplified = args.map(cqSimplifyCalc)
        if simplified.count == 1 {
            return simplified[0]
        }
        var merged: [CQCalcExpr] = []
        merged.reserveCapacity(simplified.count)
        for item in simplified {
            if let id = cqNumericIdentity(item),
                let idx = merged.firstIndex(where: {
                    guard let existing = cqNumericIdentity($0) else { return false }
                    return existing == id
                }),
                let combined = cqMergeExtremaLeaf(merged[idx], item, isMin: isMin)
            {
                merged[idx] = combined
            } else {
                merged.append(item)
            }
        }
        if merged.count == 1 {
            return merged[0]
        }
        return isMin ? .min(merged) : .max(merged)
    case .clamp(let lo, let val, let hi):
        let sLo = lo.map(cqSimplifyCalc)
        let sVal = cqSimplifyCalc(val)
        let sHi = hi.map(cqSimplifyCalc)
        if sLo == nil && sHi == nil {
            return sVal
        }
        if sLo == nil, let sHi {
            if let vVal = cqNumericScalar(sVal), let valId = cqNumericIdentity(sVal),
                let vHi = cqNumericScalar(sHi), let hiId = cqNumericIdentity(sHi), hiId == valId
            {
                return cqWithNumericScalar(sVal, cqCalcMin(vVal, vHi))
            }
            return .min([sVal, sHi])
        }
        if let sLo, sHi == nil {
            if let vVal = cqNumericScalar(sVal), let valId = cqNumericIdentity(sVal),
                let vLo = cqNumericScalar(sLo), let loId = cqNumericIdentity(sLo), loId == valId
            {
                return cqWithNumericScalar(sVal, cqCalcMax(vLo, vVal))
            }
            return .max([sLo, sVal])
        }
        if let sLo, let sHi,
            let vVal = cqNumericScalar(sVal), let valId = cqNumericIdentity(sVal),
            let vLo = cqNumericScalar(sLo), let loId = cqNumericIdentity(sLo), loId == valId,
            let vHi = cqNumericScalar(sHi), let hiId = cqNumericIdentity(sHi), hiId == valId
        {
            let clamped =
                (vLo.isNaN || vVal.isNaN || vHi.isNaN)
                ? .nan
                : cqMaxWithSignedZero(vLo, cqMinWithSignedZero(vVal, vHi))
            return cqWithNumericScalar(sVal, clamped)
        }
        return .clamp(min: sLo, val: sVal, max: sHi)
    case .abs(let sub):
        let s = cqSimplifyCalc(sub)
        if let v = cqNumericScalar(s) {
            return cqWithNumericScalar(s, abs(v))
        }
        return .abs(s)
    case .sign(let sub):
        let s = cqSimplifyCalc(sub)
        if let v = cqNumericScalar(s) {
            return .number(v.isNaN ? .nan : (v > 0 ? 1.0 : (v < 0 ? -1.0 : v)), isInteger: false)
        }
        return .sign(s)
    }
}

private func cqConsumeTopLevelMathFunction(_ cursor: inout CQTokenCursor, treeCountingAllowed: Bool) -> (CQCalcExpr, CQCalcDimensionKind)? {
    let saved = cursor
    guard case .function(let fnName) = cursor.peek() else {
        return nil
    }
    var inner = cursor.consumeBlock()
    cursor.consumeWhitespace()
    guard let expr = cqConsumeMathFunction(fnName, &inner, treeCountingAllowed: treeCountingAllowed),
        let kind = cqCalcDimensionKind(expr)
    else {
        cursor = saved
        return nil
    }
    return (cqSimplifyCalc(expr), kind)
}

private func cqConsumeNonNegativeRatioOperand(_ cursor: inout CQTokenCursor, treeCountingAllowed: Bool) -> CQRatioPart? {
    let saved = cursor
    cursor.consumeWhitespace()
    if case .number(let val, _, _) = cursor.peek() {
        if val < 0 {
            cursor = saved
            return nil
        }
        _ = cursor.consumeIncludingWhitespace()
        return .number(val)
    }
    if let (expr, kind) = cqConsumeTopLevelMathFunction(&cursor, treeCountingAllowed: treeCountingAllowed),
        case .number = kind
    {
        return .calc(expr)
    }
    cursor = saved
    return nil
}

/// Consumes a media/container feature `<value>` (`GenericMediaQueryParser.cpp` `consumeValue`).
func cqConsumeFeatureValue(_ cursor: inout CQTokenCursor, treeCountingAllowed: Bool) -> CQValue? {
    cursor.consumeWhitespace()
    guard let first = cursor.peek() else {
        return nil
    }
    if case .ident(let ident) = first {
        _ = cursor.consumeIncludingWhitespace()
        return .keyword(cqAsciiLowercase(ident))
    }
    let savedForRatio = cursor
    if let numPart = cqConsumeNonNegativeRatioOperand(&cursor, treeCountingAllowed: treeCountingAllowed) {
        if cursor.peek() == .delim("/") {
            _ = cursor.consumeIncludingWhitespace()
            if let denPart = cqConsumeNonNegativeRatioOperand(&cursor, treeCountingAllowed: treeCountingAllowed) {
                return .ratio(CQRatioValue(numerator: numPart, denominator: denPart))
            }
        }
    }
    cursor = savedForRatio

    if let (expr, kind) = cqConsumeTopLevelMathFunction(&cursor, treeCountingAllowed: treeCountingAllowed) {
        switch kind {
        case .number(let isInt):
            if isInt {
                return .integer(0, calc: expr)
            }
            return .number(0.0, calc: expr)
        case .length:
            return .length(0.0, .px, calc: expr)
        case .resolution:
            return .resolution(0.0, .dppx, calc: expr)
        default:
            return nil
        }
    }

    switch first {
    case .number(let val, let isInt, _):
        _ = cursor.consumeIncludingWhitespace()
        if isInt, val >= Double(Int32.min), val <= Double(Int32.max) {
            return .integer(Int(val), calc: nil)
        }
        return .number(val, calc: nil)
    case .dimension(let val, _, let unit, _):
        let lowerUnit = cqAsciiLowercase(unit)
        if let lenUnit = CQLengthUnit(lowercaseUnit: lowerUnit) {
            _ = cursor.consumeIncludingWhitespace()
            return .length(val, lenUnit, calc: nil)
        }
        if let resUnit = CQResolutionUnit(rawValue: lowerUnit) {
            _ = cursor.consumeIncludingWhitespace()
            return .resolution(val, resUnit, calc: nil)
        }
        return nil
    default:
        return nil
    }
}

private let cqCSSWideKeywords: Set<Swift.String> = [
    "initial",
    "inherit",
    "unset",
    "revert",
    "revert-layer",
    "revert-rule",
]

private func cqHasSubstitutionFunction(_ slice: ArraySlice<CQToken>) -> Bool {
    for tok in slice {
        if case .function(let fnName) = tok {
            if fnName.hasPrefix("--") {
                return true
            }
            let lower = cqAsciiLowercase(fnName)
            if lower == "var"
                || lower == "attr"
                || lower == "env"
                || lower == "if"
                || lower == "first-valid"
                || lower == "inherit"
                || lower == "ident"
                || lower == "random-item"
            {
                return true
            }
        }
    }
    return false
}

private func cqValidateDeclarationTokens(_ slice: ArraySlice<CQToken>) -> Bool {
    var cursor = CQTokenCursor(Array(slice))
    var depth = 0
    while let tok = cursor.peek() {
        switch tok {
        case .badString,
            .badUrl:
            return false
        case .semicolon where depth == 0:
            return false
        case .delim("!") where depth == 0:
            return false
        case .leftParen,
            .function,
            .leftBracket,
            .leftBrace:
            depth += 1
            _ = cursor.consume()
        case .rightParen,
            .rightBracket,
            .rightBrace:
            if depth == 0 {
                return false
            }
            depth -= 1
            _ = cursor.consume()
        default:
            _ = cursor.consume()
        }
    }
    return depth == 0
}

func cqParseCustomPropertyDeclaration(
    propertyName: Swift.String,
    valueCursor: inout CQTokenCursor,
    stripTrailingImportant: Bool
) -> CQCustomPropertyValue? {
    var sub = valueCursor
    valueCursor.consumeAll()
    sub.consumeWhitespace()
    if stripTrailingImportant {
        sub.consumeTrailingImportantAndWhitespace()
    } else {
        sub.trimTrailingWhitespace()
    }
    if sub.atEnd {
        return CQCustomPropertyValue(
            propertyName: propertyName,
            tokens: [],
            cssText: "",
            cssWideKeyword: nil,
            hasSubstitutionFunction: false,
            isGuaranteedInvalid: false
        )
    }
    let slice = sub.slice
    guard cqValidateDeclarationTokens(slice) else {
        return nil
    }
    var wideKeyword: Swift.String?
    if slice.count == 1, case .ident(let ident) = slice[slice.startIndex] {
        let lower = cqAsciiLowercase(ident)
        if cqCSSWideKeywords.contains(lower) {
            wideKeyword = lower
        }
    }
    let hasSub = cqHasSubstitutionFunction(slice)
    let serialized = wideKeyword ?? sub.rawSourceSlice()
    return CQCustomPropertyValue(
        propertyName: propertyName,
        tokens: Array(slice),
        cssText: serialized,
        cssWideKeyword: wideKeyword,
        hasSubstitutionFunction: hasSub,
        isGuaranteedInvalid: false
    )
}

func cqConsumeRangeComparisonOperator(_ cursor: inout CQTokenCursor) -> CQComparisonOperator? {
    guard let first = cursor.consume() else {
        return nil
    }
    guard !cursor.atEnd, case .delim(let ch) = first else {
        return nil
    }
    switch ch {
    case "=":
        cursor.consumeWhitespace()
        return .equal
    case "<":
        if cursor.peek() == .delim("=") {
            _ = cursor.consumeIncludingWhitespace()
            return .lessThanOrEqual
        }
        cursor.consumeWhitespace()
        return .lessThan
    case ">":
        if cursor.peek() == .delim("=") {
            _ = cursor.consumeIncludingWhitespace()
            return .greaterThanOrEqual
        }
        cursor.consumeWhitespace()
        return .greaterThan
    default:
        return nil
    }
}

private func cqConsumeFeatureName(_ cursor: inout CQTokenCursor) -> Swift.String? {
    guard case .ident(let raw) = cursor.peek() else {
        return nil
    }
    _ = cursor.consumeIncludingWhitespace()
    if cqIsCustomPropertyName(raw) {
        return raw
    }
    return cqAsciiLowercase(raw)
}

private func cqEvaluateConstantCalcDeprecated(_ expr: CQCalcExpr) -> Double {
    switch expr {
    case .number(let v, _),
        .percentage(let v):
        return v
    case .length(let v, _),
        .angle(let v, _),
        .time(let v, _),
        .frequency(let v, _),
        .resolution(let v, _):
        return v
    case .constantPi:
        return Double.pi
    case .constantE:
        return 0x1.5bf0a8b145769p+1
    case .constantInfinity:
        return Double.infinity
    case .constantNegativeInfinity:
        return -Double.infinity
    case .constantNaN:
        return Double.nan
    case .siblingIndex,
        .siblingCount:
        return 1.0
    case .negate(let sub):
        return -cqEvaluateConstantCalcDeprecated(sub)
    case .abs(let sub):
        return abs(cqEvaluateConstantCalcDeprecated(sub))
    case .sign(let sub):
        let v = cqEvaluateConstantCalcDeprecated(sub)
        if v.isNaN || v == 0.0 {
            return v
        }
        return v > 0 ? 1.0 : -1.0
    case .add(let a, let b):
        return cqEvaluateConstantCalcDeprecated(a) + cqEvaluateConstantCalcDeprecated(b)
    case .subtract(let a, let b):
        return cqEvaluateConstantCalcDeprecated(a) - cqEvaluateConstantCalcDeprecated(b)
    case .multiply(let a, let b):
        return cqEvaluateConstantCalcDeprecated(a) * cqEvaluateConstantCalcDeprecated(b)
    case .divide(let a, let b):
        let den = cqEvaluateConstantCalcDeprecated(b)
        return den == 0.0 ? Double.infinity : (cqEvaluateConstantCalcDeprecated(a) / den)
    case .min(let list):
        guard let first = list.first else {
            return .nan
        }
        var best = cqEvaluateConstantCalcDeprecated(first)
        if best.isNaN {
            return .nan
        }
        for item in list.dropFirst() {
            let v = cqEvaluateConstantCalcDeprecated(item)
            if v.isNaN {
                return .nan
            }
            best = cqMinWithSignedZero(best, v)
        }
        return best
    case .max(let list):
        guard let first = list.first else {
            return .nan
        }
        var best = cqEvaluateConstantCalcDeprecated(first)
        if best.isNaN {
            return .nan
        }
        for item in list.dropFirst() {
            let v = cqEvaluateConstantCalcDeprecated(item)
            if v.isNaN {
                return .nan
            }
            best = cqMaxWithSignedZero(best, v)
        }
        return best
    case .clamp(let lo, let val, let hi):
        var v = cqEvaluateConstantCalcDeprecated(val)
        if v.isNaN {
            return .nan
        }
        if let hi {
            let h = cqEvaluateConstantCalcDeprecated(hi)
            if h.isNaN {
                return .nan
            }
            v = cqMinWithSignedZero(v, h)
        }
        if let lo {
            let l = cqEvaluateConstantCalcDeprecated(lo)
            if l.isNaN {
                return .nan
            }
            v = cqMaxWithSignedZero(l, v)
        }
        return v
    }
}

func cqValidateFeatureAgainstSchema(_ feature: inout CQFeature, schema: CQFeatureSchema) -> Bool {
    func validateSingleValue(_ value: inout CQValue) -> Bool {
        switch schema.valueType {
        case .integer:
            if case .integer = value {
                return true
            }
            return false
        case .number:
            switch value {
            case .integer,
                .number:
                return true
            default:
                return false
            }
        case .length:
            switch value {
            case .length:
                return true
            case .integer(let raw, let calc):
                return calc != nil || raw == 0
            default:
                return false
            }
        case .resolution:
            if case .resolution = value {
                return true
            }
            return false
        case .identifier:
            if case .keyword(let kw) = value {
                return schema.allowsKeyword(kw)
            }
            return false
        case .ratio:
            switch value {
            case .ratio:
                return true
            case .integer(let raw, let calc):
                let resolved = calc.map { max(cqEvaluateConstantCalcDeprecated($0), 0.0) } ?? Double(raw)
                if resolved < 0 {
                    return false
                }
                let numPart: CQRatioPart = calc.map { .calc($0) } ?? .number(Double(raw))
                value = .ratio(CQRatioValue(numerator: numPart, denominator: .number(1.0)))
                return true
            case .number(let raw, let calc):
                let resolved = calc.map { max(cqEvaluateConstantCalcDeprecated($0), 0.0) } ?? raw
                if resolved < 0 {
                    return false
                }
                let numPart: CQRatioPart = calc.map { .calc($0) } ?? .number(raw)
                value = .ratio(CQRatioValue(numerator: numPart, denominator: .number(1.0)))
                return true
            default:
                return false
            }
        case .customProperty:
            return false
        }
    }

    if schema.syntaxType == .discrete {
        if feature.syntax == .range {
            feature.schemaKind = .none
            return false
        }
        if let right = feature.rightComparison, right.op != .equal {
            feature.schemaKind = .none
            return false
        }
    }
    if var left = feature.leftComparison {
        var v = left.value
        guard validateSingleValue(&v) else {
            feature.schemaKind = .none
            return false
        }
        left = CQComparison(op: left.op, value: v)
        feature.leftComparison = left
    }
    if var right = feature.rightComparison {
        var v = right.value
        guard validateSingleValue(&v) else {
            feature.schemaKind = .none
            return false
        }
        right = CQComparison(op: right.op, value: v)
        feature.rightComparison = right
    }
    feature.schemaKind = schema.kind
    return true
}

private func cqIsExcludedContainerName(_ lower: Swift.String) -> Bool {
    switch lower {
    case "none", "and", "or", "not", "initial", "inherit", "unset",
        "revert", "revert-layer", "revert-rule", "default":
        return true
    default:
        return false
    }
}

private func cqLookupNonStyleSchema(
    _ featureName: Swift.String,
    inFunction: Swift.String?,
    scrollStateEnabled: Bool
) -> CQFeatureSchema? {
    if inFunction == "scroll-state" {
        guard scrollStateEnabled else {
            return nil
        }
        return cqScrollStateSchema(forLowercaseName: featureName)
    }
    if inFunction == nil {
        return cqSizeSchema(forLowercaseName: featureName)
    }
    return nil
}

private func cqConsumeBooleanOrPlainFeature(
    _ cursor: inout CQTokenCursor,
    inFunction: Swift.String?,
    scrollStateEnabled: Bool,
    treeCountingAllowed: Bool
) -> CQFeature? {
    guard let rawName = cqConsumeFeatureName(&cursor), !rawName.isEmpty else {
        return nil
    }
    let featureName: Swift.String
    let op: CQComparisonOperator
    if cqIsCustomPropertyName(rawName) {
        return nil
    } else if rawName.hasPrefix("min-") {
        featureName = Swift.String(rawName.dropFirst(4))
        op = .greaterThanOrEqual
    } else if rawName.hasPrefix("max-") {
        featureName = Swift.String(rawName.dropFirst(4))
        op = .lessThanOrEqual
    } else {
        featureName = rawName
        op = .equal
    }
    guard
        let validSchema = cqLookupNonStyleSchema(
            featureName,
            inFunction: inFunction,
            scrollStateEnabled: scrollStateEnabled
        )
    else {
        return nil
    }
    cursor.consumeWhitespace()
    if cursor.atEnd {
        guard op == .equal else {
            return nil
        }
        return CQFeature(
            name: featureName,
            syntax: .boolean,
            functionName: nil,
            leftComparison: nil,
            rightComparison: nil,
            subject: nil,
            schemaKind: validSchema.kind
        )
    }
    guard cursor.peek() == .colon else {
        return nil
    }
    _ = cursor.consumeIncludingWhitespace()
    guard let value = cqConsumeFeatureValue(&cursor, treeCountingAllowed: treeCountingAllowed) else {
        return nil
    }
    cursor.consumeWhitespace()
    guard cursor.atEnd else {
        return nil
    }
    var feature = CQFeature(
        name: featureName,
        syntax: .plain,
        functionName: nil,
        leftComparison: nil,
        rightComparison: CQComparison(op: op, value: value),
        subject: nil,
        schemaKind: .none
    )
    return cqValidateFeatureAgainstSchema(&feature, schema: validSchema) ? feature : nil
}

private func cqConsumeRangeFeature(
    _ cursor: inout CQTokenCursor,
    inFunction: Swift.String?,
    scrollStateEnabled: Bool,
    treeCountingAllowed: Bool
) -> CQFeature? {
    var didFail = false
    var leftComparison: CQComparison?
    cursor.consumeWhitespace()
    if let first = cursor.peek() {
        var isIdent = false
        if case .ident = first {
            isIdent = true
        }
        if !isIdent {
            if let val = cqConsumeFeatureValue(&cursor, treeCountingAllowed: treeCountingAllowed) {
                if let op = cqConsumeRangeComparisonOperator(&cursor) {
                    leftComparison = CQComparison(op: op, value: val)
                } else {
                    didFail = true
                }
            }
        }
    }
    if didFail {
        return nil
    }
    guard let featureName = cqConsumeFeatureName(&cursor), !featureName.isEmpty,
        let validSchema = cqLookupNonStyleSchema(
            featureName,
            inFunction: inFunction,
            scrollStateEnabled: scrollStateEnabled
        ),
        validSchema.syntaxType == .range
    else {
        return nil
    }
    var rightComparison: CQComparison?
    if !cursor.atEnd {
        if let op = cqConsumeRangeComparisonOperator(&cursor) {
            if let val = cqConsumeFeatureValue(&cursor, treeCountingAllowed: treeCountingAllowed) {
                rightComparison = CQComparison(op: op, value: val)
            } else {
                didFail = true
            }
        }
    }
    cursor.consumeWhitespace()
    guard !didFail && cursor.atEnd else {
        return nil
    }
    guard leftComparison != nil || rightComparison != nil else {
        return nil
    }
    if let left = leftComparison, let right = rightComparison {
        guard cqIsConsistentThreeWayComparison(left.op, right.op) else {
            return nil
        }
    }
    var feature = CQFeature(
        name: featureName,
        syntax: .range,
        functionName: nil,
        leftComparison: leftComparison,
        rightComparison: rightComparison,
        subject: nil,
        schemaKind: .none
    )
    return cqValidateFeatureAgainstSchema(&feature, schema: validSchema) ? feature : nil
}

private func cqIsStyleComparisonDelimiter(_ tok: CQToken) -> Bool {
    switch tok {
    case .delim("<"),
        .delim(">"),
        .delim("="):
        true
    default:
        false
    }
}

/// Parses `<style-range>` per `ContainerQueryParser.cpp` (`consumeStyleRangeFeature`).
private func cqConsumeStyleRangeFeature(_ cursor: inout CQTokenCursor) -> CQFeature? {
    struct StyleOperand {
        let customPropertyName: Swift.String?
        let value: CQCustomPropertyValue
    }

    func consumeOperand(_ cur: inout CQTokenCursor) -> StyleOperand? {
        let startIdx = cur.index
        while let tok = cur.peek(), !cqIsStyleComparisonDelimiter(tok) {
            cur.consumeComponentValue()
        }
        var opCursor = CQTokenCursor(
            cur.tokens,
            start: startIdx,
            end: cur.index,
            source: cur.source,
            spans: cur.spans
        )
        opCursor.consumeWhitespace()
        opCursor.trimTrailingWhitespace()
        guard !opCursor.atEnd else {
            return nil
        }
        let bareName = cqBareCustomPropertyName(opCursor.slice)
        let declName = bareName ?? "--style-range-operand"
        guard
            let decl = cqParseCustomPropertyDeclaration(
                propertyName: declName,
                valueCursor: &opCursor,
                stripTrailingImportant: false
            )
        else {
            return nil
        }
        return StyleOperand(customPropertyName: bareName, value: decl)
    }

    guard let firstOperand = consumeOperand(&cursor) else {
        return nil
    }
    guard let firstOp = cqConsumeRangeComparisonOperator(&cursor) else {
        return nil
    }
    guard let secondOperand = consumeOperand(&cursor) else {
        return nil
    }
    var secondOp: CQComparisonOperator?
    var thirdOperand: StyleOperand?
    if !cursor.atEnd {
        guard let parsedOp = cqConsumeRangeComparisonOperator(&cursor),
            let parsedThird = consumeOperand(&cursor)
        else {
            return nil
        }
        secondOp = parsedOp
        thirdOperand = parsedThird
    }
    cursor.consumeWhitespace()
    guard cursor.atEnd else {
        return nil
    }
    if let secondOp {
        guard cqIsConsistentThreeWayComparison(firstOp, secondOp) else {
            return nil
        }
    }

    var feature = CQFeature(
        name: "",
        syntax: .range,
        functionName: nil,
        leftComparison: nil,
        rightComparison: nil,
        subject: nil,
        schemaKind: .style
    )

    func assignCenter(_ target: inout CQFeature, _ center: StyleOperand) {
        if let bare = center.customPropertyName {
            target.name = bare
        } else {
            target.subject = .customProperty(center.value)
        }
    }

    if let secondOp, let thirdOperand {
        feature.leftComparison = CQComparison(op: firstOp, value: .customProperty(firstOperand.value))
        assignCenter(&feature, secondOperand)
        feature.rightComparison = CQComparison(op: secondOp, value: .customProperty(thirdOperand.value))
    } else {
        assignCenter(&feature, firstOperand)
        feature.rightComparison = CQComparison(op: firstOp, value: .customProperty(secondOperand.value))
    }
    return feature
}

/// Parses a `style(...)` boolean, plain, or `<style-range>` feature (`ContainerQueryParser.cpp`).
private func cqConsumeStyleFeature(_ cursor: inout CQTokenCursor) -> CQFeature? {
    let savedForRange = cursor
    if let name = cqConsumeFeatureName(&cursor), cqIsCustomPropertyName(name) {
        cursor.consumeWhitespace()
        if cursor.atEnd {
            return CQFeature(
                name: name,
                syntax: .boolean,
                functionName: nil,
                leftComparison: nil,
                rightComparison: nil,
                subject: nil,
                schemaKind: .style
            )
        }
        if cursor.peek() == .colon {
            _ = cursor.consumeIncludingWhitespace()
            guard
                let decl = cqParseCustomPropertyDeclaration(
                    propertyName: name,
                    valueCursor: &cursor,
                    stripTrailingImportant: true
                ),
                cursor.atEnd
            else {
                return nil
            }
            return CQFeature(
                name: name,
                syntax: .plain,
                functionName: nil,
                leftComparison: nil,
                rightComparison: CQComparison(op: .equal, value: .customProperty(decl)),
                subject: nil,
                schemaKind: .style
            )
        }
    }
    cursor = savedForRange
    return cqConsumeStyleRangeFeature(&cursor)
}

private func cqConsumeAndValidateFeature(
    _ cursor: inout CQTokenCursor,
    inFunction: Swift.String?,
    scrollStateEnabled: Bool,
    treeCountingEnabled: Bool = true
) -> CQFeature? {
    if inFunction == "style" {
        return cqConsumeStyleFeature(&cursor)
    }
    let saved = cursor
    if let plain = cqConsumeBooleanOrPlainFeature(
        &cursor,
        inFunction: inFunction,
        scrollStateEnabled: scrollStateEnabled,
        treeCountingAllowed: treeCountingEnabled
    ) {
        return plain
    }
    cursor = saved
    return cqConsumeRangeFeature(
        &cursor,
        inFunction: inFunction,
        scrollStateEnabled: scrollStateEnabled,
        treeCountingAllowed: treeCountingEnabled
    )
}

private func cqConsumeQueryInParens(
    _ cursor: inout CQTokenCursor,
    inFunction: Swift.String?,
    scrollStateEnabled: Bool,
    treeCountingEnabled: Bool = true
) -> CQQueryInParens? {
    cursor.consumeWhitespace()
    guard let first = cursor.peek() else {
        return nil
    }
    var rawFunctionName: Swift.String?
    var canonicalFunctionName: Swift.String?
    if case .function(let fnName) = first {
        if inFunction != nil {
            return nil
        }
        let lowerFn = cqAsciiLowercase(fnName)
        let isValidFn = (lowerFn == "style" || lowerFn == "scroll-state")
        if !isValidFn {
            let fnBlock = cursor.consumeBlock()
            cursor.consumeWhitespace()
            var validation = fnBlock
            guard validation.consumeAnyValue() else {
                return nil
            }
            return .generalEnclosed(
                CQGeneralEnclosed(name: fnName, text: fnBlock.rawSourceSlice())
            )
        }
        rawFunctionName = fnName
        canonicalFunctionName = lowerFn
    } else if first != .leftParen {
        return nil
    }

    let originalBlock = cursor.consumeBlock()
    cursor.consumeWhitespace()

    var trimmedBlock = originalBlock
    trimmedBlock.consumeWhitespace()

    let scopedFunction = canonicalFunctionName ?? inFunction

    var featureAttempt = trimmedBlock
    if var feature = cqConsumeAndValidateFeature(
        &featureAttempt,
        inFunction: scopedFunction,
        scrollStateEnabled: scrollStateEnabled,
        treeCountingEnabled: treeCountingEnabled
    ) {
        feature.functionName = canonicalFunctionName
        return .feature(feature)
    }

    var conditionAttempt = trimmedBlock
    if var nestedCondition = cqConsumeCondition(
        &conditionAttempt,
        inFunction: scopedFunction,
        scrollStateEnabled: scrollStateEnabled,
        treeCountingEnabled: treeCountingEnabled,
        requireEndOfInput: false
    ) {
        nestedCondition.functionName = canonicalFunctionName
        return .condition(nestedCondition)
    }

    var validation = originalBlock
    guard validation.consumeAnyValue() else {
        return nil
    }
    return .generalEnclosed(
        CQGeneralEnclosed(name: rawFunctionName ?? "", text: originalBlock.rawSourceSlice())
    )
}

func cqConsumeCondition(
    _ cursor: inout CQTokenCursor,
    inFunction: Swift.String?,
    scrollStateEnabled: Bool,
    treeCountingEnabled: Bool = true,
    requireEndOfInput: Bool
) -> CQCondition? {
    cursor.consumeWhitespace()
    if case .ident(let ident) = cursor.peek(), cqEqualLettersIgnoringASCIICase(ident, "not") {
        _ = cursor.consumeIncludingWhitespace()
        guard
            let single = cqConsumeQueryInParens(
                &cursor,
                inFunction: inFunction,
                scrollStateEnabled: scrollStateEnabled,
                treeCountingEnabled: treeCountingEnabled
            )
        else {
            return nil
        }
        guard cursor.atEnd else {
            return nil
        }
        return CQCondition(logicalOperator: .notOp, queries: [single], functionName: nil)
    }

    var queries: [CQQueryInParens] = []
    queries.reserveCapacity(4)
    var logicalOp: CQLogicalOperator = .andOp
    while true {
        if !queries.isEmpty {
            guard case .ident(let opIdent) = cursor.peek() else {
                break
            }
            let nextOp: CQLogicalOperator
            if cqEqualLettersIgnoringASCIICase(opIdent, "and") {
                nextOp = .andOp
            } else if cqEqualLettersIgnoringASCIICase(opIdent, "or") {
                nextOp = .orOp
            } else {
                break
            }
            _ = cursor.consumeIncludingWhitespace()
            if queries.count > 1 && logicalOp != nextOp {
                return nil
            }
            logicalOp = nextOp
        }
        guard
            let q = cqConsumeQueryInParens(
                &cursor,
                inFunction: inFunction,
                scrollStateEnabled: scrollStateEnabled,
                treeCountingEnabled: treeCountingEnabled
            )
        else {
            return nil
        }
        queries.append(q)
        if cursor.atEnd {
            break
        }
    }
    if requireEndOfInput && !cursor.atEnd {
        return nil
    }
    return CQCondition(logicalOperator: logicalOp, queries: queries, functionName: nil)
}

/// Consumes a single `<container-condition>` (`ContainerQueryParser::consumeContainerCondition`).
func cqConsumeContainerCondition(
    _ cursor: inout CQTokenCursor,
    scrollStateEnabled: Bool = true,
    treeCountingEnabled: Bool = true
) -> CQContainerCondition? {
    cursor.consumeWhitespace()
    guard let first = cursor.peek() else {
        return nil
    }
    var containerName = ""
    switch first {
    case .leftParen,
        .function:
        break
    case .ident(let ident):
        let lower = cqAsciiLowercase(ident)
        if !cqIsExcludedContainerName(lower) {
            containerName = ident
            _ = cursor.consumeIncludingWhitespace()
        }
    default:
        break
    }

    let parsedCondition = cqConsumeCondition(
        &cursor,
        inFunction: nil,
        scrollStateEnabled: scrollStateEnabled,
        treeCountingEnabled: treeCountingEnabled,
        requireEndOfInput: false
    )

    let finalCondition: CQCondition
    if let cond = parsedCondition {
        finalCondition = cond
    } else {
        guard !containerName.isEmpty else {
            return nil
        }
        finalCondition = CQCondition()
    }

    let (requirements, unknown) = cqAnalyzeCondition(finalCondition)
    return CQContainerCondition(
        name: containerName,
        condition: finalCondition,
        requirements: requirements,
        containsUnknownFeature: unknown
    )
}

/// Consumes a comma-separated `<container-condition>#` (`ContainerQueryParser::consumeContainerQuery`).
func cqConsumeContainerQuery(
    _ cursor: inout CQTokenCursor,
    scrollStateEnabled: Bool = true,
    treeCountingEnabled: Bool = true
) -> [CQContainerCondition]? {
    cursor.consumeWhitespace()
    guard !cursor.atEnd else {
        return nil
    }
    var results: [CQContainerCondition] = []
    results.reserveCapacity(2)
    while true {
        guard
            let item = cqConsumeContainerCondition(
                &cursor,
                scrollStateEnabled: scrollStateEnabled,
                treeCountingEnabled: treeCountingEnabled
            )
        else {
            return nil
        }
        results.append(item)
        cursor.consumeWhitespace()
        if cursor.peek() == .comma {
            _ = cursor.consumeIncludingWhitespace()
            continue
        }
        break
    }
    guard cursor.atEnd && !results.isEmpty else {
        return nil
    }
    return results
}

func cqParseContainerQuery(
    _ cssText: Swift.String,
    scrollStateEnabled: Bool = true,
    treeCountingEnabled: Bool = true
) -> [CQContainerCondition]? {
    var cursor = CQTokenCursor(source: cssText)
    return cqConsumeContainerQuery(
        &cursor,
        scrollStateEnabled: scrollStateEnabled,
        treeCountingEnabled: treeCountingEnabled
    )
}

/// 26.6 fixed-point length matching `WebCore::LayoutUnit` (`kFixedPointDenominator = 64`).
struct CQLayoutUnit: Comparable, Equatable {
    static let scale: Double = 64.0
    let rawValue: Int32

    @inline(always)
    init(rawValue: Int32) {
        self.rawValue = rawValue
    }

    @inline(always)
    init(px: Double) {
        if px.isNaN {
            self.rawValue = 0
            return
        }
        let scaled = (px * CQLayoutUnit.scale).rounded(.towardZero)
        if scaled >= Double(Int32.max) {
            self.rawValue = Int32.max
        } else if scaled <= Double(Int32.min) {
            self.rawValue = Int32.min
        } else {
            self.rawValue = Int32(scaled)
        }
    }

    @inline(never)
    func unapplyingZoom(_ zoom: Double) -> CQLayoutUnit {
        guard zoom > 0.0 && zoom != 1.0 else {
            return self
        }
        let unzoomed = (Double(rawValue) / zoom).rounded(.towardZero)
        if unzoomed >= Double(Int32.max) {
            return CQLayoutUnit(rawValue: Int32.max)
        }
        if unzoomed <= Double(Int32.min) {
            return CQLayoutUnit(rawValue: Int32.min)
        }
        return CQLayoutUnit(rawValue: Int32(unzoomed))
    }

    @inline(always)
    var doublePx: Double {
        Double(rawValue) / CQLayoutUnit.scale
    }

    static func < (lhs: CQLayoutUnit, rhs: CQLayoutUnit) -> Bool {
        lhs.rawValue < rhs.rawValue
    }
}

struct CQLayoutSize: Equatable {
    var width: CQLayoutUnit
    var height: CQLayoutUnit

    var transposed: CQLayoutSize {
        CQLayoutSize(width: height, height: width)
    }
}

enum CQBoxSide: UInt8, Equatable {
    case top = 0
    case right = 1
    case bottom = 2
    case left = 3
}

enum CQBoxAxis: UInt8, Equatable {
    case horizontal = 0
    case vertical = 1
}

struct CQRectEdgesBool: Equatable {
    var top: Bool = false
    var right: Bool = false
    var bottom: Bool = false
    var left: Bool = false

    func at(_ side: CQBoxSide) -> Bool {
        switch side {
        case .top:
            top
        case .right:
            right
        case .bottom:
            bottom
        case .left:
            left
        }
    }

    var any: Bool {
        top || right || bottom || left
    }
}

enum CQWritingModeBlockFlow: UInt8, Equatable {
    case horizontalTb = 0
    case verticalRl = 1
    case verticalLr = 2
    case sidewaysRl = 3
    case sidewaysLr = 4
    case horizontalBt = 5

    var isHorizontal: Bool {
        self == .horizontalTb || self == .horizontalBt
    }
}

struct CQWritingMode: Equatable {
    var blockFlow: CQWritingModeBlockFlow = .horizontalTb
    var isInlineLTR: Bool = true

    var isHorizontal: Bool {
        blockFlow.isHorizontal
    }

    func mapBlockStart() -> CQBoxSide {
        switch blockFlow {
        case .horizontalTb:
            .top
        case .horizontalBt:
            .bottom
        case .verticalRl,
            .sidewaysRl:
            .right
        case .verticalLr,
            .sidewaysLr:
            .left
        }
    }

    func mapBlockEnd() -> CQBoxSide {
        switch blockFlow {
        case .horizontalTb:
            .bottom
        case .horizontalBt:
            .top
        case .verticalRl,
            .sidewaysRl:
            .left
        case .verticalLr,
            .sidewaysLr:
            .right
        }
    }

    func mapInlineStart() -> CQBoxSide {
        switch blockFlow {
        case .horizontalTb,
            .horizontalBt:
            isInlineLTR ? .left : .right
        case .verticalRl,
            .verticalLr,
            .sidewaysRl:
            isInlineLTR ? .top : .bottom
        case .sidewaysLr:
            isInlineLTR ? .bottom : .top
        }
    }

    func mapInlineEnd() -> CQBoxSide {
        switch blockFlow {
        case .horizontalTb,
            .horizontalBt:
            isInlineLTR ? .right : .left
        case .verticalRl,
            .verticalLr,
            .sidewaysRl:
            isInlineLTR ? .bottom : .top
        case .sidewaysLr:
            isInlineLTR ? .top : .bottom
        }
    }

    var blockAxis: CQBoxAxis {
        isHorizontal ? .vertical : .horizontal
    }

    var inlineAxis: CQBoxAxis {
        isHorizontal ? .horizontal : .vertical
    }
}

struct CQScrollStateSnapshot: Equatable {
    var scrollableEdges: CQRectEdgesBool = CQRectEdgesBool()
    var scrolledDirections: CQRectEdgesBool = CQRectEdgesBool()
}

struct CQCustomPropertyEntry: Equatable {
    var tokens: [CQToken]
    var isGuaranteedInvalid: Bool = false
    var isAttrTainted: Bool = false
}

struct CQConversionMetrics: Equatable, BitwiseCopyable {
    var fontSizePx: Double = 16.0
    var rootFontSizePx: Double = 16.0
    var lineHeightPx: Double = 19.2
    var rootLineHeightPx: Double = 19.2
    var xHeightPx: Double?
    var rootXHeightPx: Double?
    var capHeightPx: Double?
    var rootCapHeightPx: Double?
    var zeroWidthPx: Double?
    var rootZeroWidthPx: Double?
    var ideogramWidthPx: Double?
    var rootIdeogramWidthPx: Double?
    var viewportWidthPx: Double = 0.0
    var viewportHeightPx: Double = 0.0
    var smallViewportWidthPx: Double?
    var smallViewportHeightPx: Double?
    var largeViewportWidthPx: Double?
    var largeViewportHeightPx: Double?
    var dynamicViewportWidthPx: Double?
    var dynamicViewportHeightPx: Double?
    var isViewportHorizontalWritingMode: Bool = true
    var outerContainerWidthPx: Double?
    var outerContainerHeightPx: Double?
    var isOuterContainerHorizontalWritingMode: Bool = true
    var cqw100Px: Double?
    var cqh100Px: Double?
    var cqi100Px: Double?
    var cqb100Px: Double?
    var usedZoom: Double = 1.0
    var siblingIndex: Int = 1
    var siblingCount: Int = 1
    var treeCountingEnabled: Bool = true

    func resolveLengthUnitFactor(_ unit: CQLengthUnit, applyZoomToAbsolute: Bool) -> Double {
        let absZoom = applyZoomToAbsolute ? usedZoom : 1.0
        let svw = smallViewportWidthPx ?? viewportWidthPx
        let svh = smallViewportHeightPx ?? viewportHeightPx
        let lvw = largeViewportWidthPx ?? viewportWidthPx
        let lvh = largeViewportHeightPx ?? viewportHeightPx
        let dvw = dynamicViewportWidthPx ?? viewportWidthPx
        let dvh = dynamicViewportHeightPx ?? viewportHeightPx
        let fallbackCqw = outerContainerWidthPx ?? svw
        let fallbackCqh = outerContainerHeightPx ?? svh
        let cqw100 = cqw100Px ?? fallbackCqw
        let cqh100 = cqh100Px ?? fallbackCqh
        let cqi100 = cqi100Px ?? (isOuterContainerHorizontalWritingMode ? fallbackCqw : fallbackCqh)
        let cqb100 = cqb100Px ?? (isOuterContainerHorizontalWritingMode ? fallbackCqh : fallbackCqw)

        switch unit {
        case .px:
            return 1.0 * absZoom
        case .cm:
            return (96.0 / 2.54) * absZoom
        case .mm:
            return (96.0 / 25.4) * absZoom
        case .q:
            return (96.0 / 101.6) * absZoom
        case .in:
            return 96.0 * absZoom
        case .pt:
            return (96.0 / 72.0) * absZoom
        case .pc:
            return 16.0 * absZoom
        case .em:
            return fontSizePx * absZoom
        case .rem:
            return rootFontSizePx * absZoom
        case .ex:
            return (xHeightPx ?? (fontSizePx * 0.5)) * absZoom
        case .rex:
            return (rootXHeightPx ?? (rootFontSizePx * 0.5)) * absZoom
        case .cap:
            return (capHeightPx ?? (fontSizePx * 0.7)) * absZoom
        case .rcap:
            return (rootCapHeightPx ?? (rootFontSizePx * 0.7)) * absZoom
        case .ch:
            return (zeroWidthPx ?? (fontSizePx * 0.5)) * absZoom
        case .rch:
            return (rootZeroWidthPx ?? (rootFontSizePx * 0.5)) * absZoom
        case .ic:
            return (ideogramWidthPx ?? fontSizePx) * absZoom
        case .ric:
            return (rootIdeogramWidthPx ?? rootFontSizePx) * absZoom
        case .lh:
            return lineHeightPx * absZoom
        case .rlh:
            return rootLineHeightPx * absZoom
        case .vw:
            return (viewportWidthPx / 100.0) * absZoom
        case .vh:
            return (viewportHeightPx / 100.0) * absZoom
        case .vi:
            return ((isViewportHorizontalWritingMode ? viewportWidthPx : viewportHeightPx) / 100.0) * absZoom
        case .vb:
            return ((isViewportHorizontalWritingMode ? viewportHeightPx : viewportWidthPx) / 100.0) * absZoom
        case .vmin:
            return (min(viewportWidthPx, viewportHeightPx) / 100.0) * absZoom
        case .vmax:
            return (max(viewportWidthPx, viewportHeightPx) / 100.0) * absZoom
        case .svw:
            return (svw / 100.0) * absZoom
        case .svh:
            return (svh / 100.0) * absZoom
        case .svi:
            return ((isViewportHorizontalWritingMode ? svw : svh) / 100.0) * absZoom
        case .svb:
            return ((isViewportHorizontalWritingMode ? svh : svw) / 100.0) * absZoom
        case .svmin:
            return (min(svw, svh) / 100.0) * absZoom
        case .svmax:
            return (max(svw, svh) / 100.0) * absZoom
        case .lvw:
            return (lvw / 100.0) * absZoom
        case .lvh:
            return (lvh / 100.0) * absZoom
        case .lvi:
            return ((isViewportHorizontalWritingMode ? lvw : lvh) / 100.0) * absZoom
        case .lvb:
            return ((isViewportHorizontalWritingMode ? lvh : lvw) / 100.0) * absZoom
        case .lvmin:
            return (min(lvw, lvh) / 100.0) * absZoom
        case .lvmax:
            return (max(lvw, lvh) / 100.0) * absZoom
        case .dvw:
            return (dvw / 100.0) * absZoom
        case .dvh:
            return (dvh / 100.0) * absZoom
        case .dvi:
            return ((isViewportHorizontalWritingMode ? dvw : dvh) / 100.0) * absZoom
        case .dvb:
            return ((isViewportHorizontalWritingMode ? dvh : dvw) / 100.0) * absZoom
        case .dvmin:
            return (min(dvw, dvh) / 100.0) * absZoom
        case .dvmax:
            return (max(dvw, dvh) / 100.0) * absZoom
        case .cqw:
            return (cqw100 / 100.0) * absZoom
        case .cqh:
            return (cqh100 / 100.0) * absZoom
        case .cqi:
            return (cqi100 / 100.0) * absZoom
        case .cqb:
            return (cqb100 / 100.0) * absZoom
        case .cqmin:
            return (min(cqi100, cqb100) / 100.0) * absZoom
        case .cqmax:
            return (max(cqi100, cqb100) / 100.0) * absZoom
        }
    }
}

func cqEvaluateCalcExpr(
    _ expr: CQCalcExpr,
    metrics: CQConversionMetrics,
    applyZoomToAbsoluteLengths: Bool
) -> Double? {
    switch expr {
    case .number(let v, _):
        return v
    case .percentage(let p):
        return p
    case .length(let v, let unit):
        return v * metrics.resolveLengthUnitFactor(unit, applyZoomToAbsolute: applyZoomToAbsoluteLengths)
    case .angle(let v, let unit):
        return v * unit.canonicalDegreesFactor
    case .time(let v, let unit):
        return v * unit.canonicalSecondsFactor
    case .frequency(let v, let unit):
        return v * unit.canonicalHertzFactor
    case .resolution(let v, let unit):
        return v * unit.canonicalDppxFactor
    case .constantPi:
        return Double.pi
    case .constantE:
        return 0x1.5bf0a8b145769p+1
    case .constantInfinity:
        return Double.infinity
    case .constantNegativeInfinity:
        return -Double.infinity
    case .constantNaN:
        return Double.nan
    case .siblingIndex:
        return Double(metrics.siblingIndex)
    case .siblingCount:
        return Double(metrics.siblingCount)
    case .negate(let sub):
        guard let val = cqEvaluateCalcExpr(sub, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
            return nil
        }
        return -val
    case .abs(let sub):
        guard let val = cqEvaluateCalcExpr(sub, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
            return nil
        }
        return abs(val)
    case .sign(let sub):
        guard let val = cqEvaluateCalcExpr(sub, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
            return nil
        }
        if val.isNaN || val == 0.0 {
            return val
        }
        return val > 0 ? 1.0 : -1.0
    case .add(let a, let b):
        guard
            let va = cqEvaluateCalcExpr(a, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths),
            let vb = cqEvaluateCalcExpr(b, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths)
        else {
            return nil
        }
        return va + vb
    case .subtract(let a, let b):
        guard
            let va = cqEvaluateCalcExpr(a, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths),
            let vb = cqEvaluateCalcExpr(b, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths)
        else {
            return nil
        }
        return va - vb
    case .multiply(let a, let b):
        guard
            let va = cqEvaluateCalcExpr(a, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths),
            let vb = cqEvaluateCalcExpr(b, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths)
        else {
            return nil
        }
        return va * vb
    case .divide(let a, let b):
        guard
            let va = cqEvaluateCalcExpr(a, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths),
            let vb = cqEvaluateCalcExpr(b, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths)
        else {
            return nil
        }
        if vb == 0.0 {
            if va == 0.0 || va.isNaN {
                return Double.nan
            }
            return va > 0 ? Double.infinity : -Double.infinity
        }
        return va / vb
    case .min(let list):
        guard let first = list.first,
            var best = cqEvaluateCalcExpr(first, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths)
        else {
            return nil
        }
        if best.isNaN {
            return Double.nan
        }
        for item in list.dropFirst() {
            guard let v = cqEvaluateCalcExpr(item, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
                return nil
            }
            if v.isNaN {
                return Double.nan
            }
            best = cqMinWithSignedZero(best, v)
        }
        return best
    case .max(let list):
        guard let first = list.first,
            var best = cqEvaluateCalcExpr(first, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths)
        else {
            return nil
        }
        if best.isNaN {
            return Double.nan
        }
        for item in list.dropFirst() {
            guard let v = cqEvaluateCalcExpr(item, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
                return nil
            }
            if v.isNaN {
                return Double.nan
            }
            best = cqMaxWithSignedZero(best, v)
        }
        return best
    case .clamp(let lo, let val, let hi):
        guard var v = cqEvaluateCalcExpr(val, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
            return nil
        }
        if v.isNaN {
            return Double.nan
        }
        if let hi {
            guard let vhi = cqEvaluateCalcExpr(hi, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
                return nil
            }
            if vhi.isNaN {
                return Double.nan
            }
            v = cqMinWithSignedZero(v, vhi)
        }
        if let lo {
            guard let vlo = cqEvaluateCalcExpr(lo, metrics: metrics, applyZoomToAbsoluteLengths: applyZoomToAbsoluteLengths) else {
                return nil
            }
            if vlo.isNaN {
                return Double.nan
            }
            v = cqMaxWithSignedZero(vlo, v)
        }
        return v
    }
}

/// Computes `ContainerQueryEvaluator::queryContainerSize` (`ContainerQueryEvaluator.cpp:240-250`).
func cqComputeQueryContainerSize(
    contentBoxSize: CQLayoutSize,
    scrollbarGutterIsAuto: Bool,
    isHorizontalWritingMode: Bool,
    hasVerticalAutoScrollbar: Bool,
    verticalScrollbarWidth: CQLayoutUnit,
    hasHorizontalAutoScrollbar: Bool,
    horizontalScrollbarHeight: CQLayoutUnit
) -> CQLayoutSize {
    var widthRaw = Int64(contentBoxSize.width.rawValue)
    var heightRaw = Int64(contentBoxSize.height.rawValue)
    let hasGutter = !scrollbarGutterIsAuto
    if hasVerticalAutoScrollbar && !(hasGutter && isHorizontalWritingMode) {
        widthRaw += Int64(verticalScrollbarWidth.rawValue)
    }
    if hasHorizontalAutoScrollbar && !(hasGutter && !isHorizontalWritingMode) {
        heightRaw += Int64(horizontalScrollbarHeight.rawValue)
    }
    let clampedW = Int32(clamping: widthRaw)
    let clampedH = Int32(clamping: heightRaw)
    return CQLayoutSize(width: CQLayoutUnit(rawValue: clampedW), height: CQLayoutUnit(rawValue: clampedH))
}

func cqComputeQueryContainerLogicalSize(
    physicalSize: CQLayoutSize,
    isHorizontalWritingMode: Bool
) -> CQLayoutSize {
    isHorizontalWritingMode ? physicalSize : physicalSize.transposed
}

struct CQFeatureEvaluationContext {
    var metrics: CQConversionMetrics = CQConversionMetrics()
    var loadedMetricsMask: UInt16 = 0
    var mqContextFlags: UInt8 = 0
    var hasRenderBox: Bool = false
    var hasParentInRenderTree: Bool = false
    var hasEligibleContainmentForSizeQuery: Bool = false
    var physicalSize: CQLayoutSize = CQLayoutSize(width: CQLayoutUnit(rawValue: 0), height: CQLayoutUnit(rawValue: 0))
    var writingMode: CQWritingMode = CQWritingMode()
    var hasParentStyle: Bool = true
    var customProperties: [Swift.String: CQCustomPropertyEntry] = [:]
    var scrollState: CQScrollStateSnapshot = CQScrollStateSnapshot()
}

private enum CQBoundSide {
    case left
    case right
}

private func cqResolveLengthBound(
    _ value: CQValue,
    metrics: CQConversionMetrics
) -> CQLayoutUnit? {
    switch value {
    case .integer(let raw, let calc):
        if let calc {
            guard let resolved = cqEvaluateCalcExpr(calc, metrics: metrics, applyZoomToAbsoluteLengths: false),
                resolved.isFinite,
                Int(resolved.rounded(.towardZero)) == 0
            else {
                return nil
            }
            return CQLayoutUnit(rawValue: 0)
        }
        return raw == 0 ? CQLayoutUnit(rawValue: 0) : nil
    case .number(let raw, let calc):
        if let calc {
            guard let resolved = cqEvaluateCalcExpr(calc, metrics: metrics, applyZoomToAbsoluteLengths: false),
                resolved == 0.0
            else {
                return nil
            }
            return CQLayoutUnit(rawValue: 0)
        }
        return raw == 0.0 ? CQLayoutUnit(rawValue: 0) : nil
    case .length(let raw, let unit, let calc):
        if let calc {
            guard let px = cqEvaluateCalcExpr(calc, metrics: metrics, applyZoomToAbsoluteLengths: false),
                !px.isNaN
            else {
                return nil
            }
            return CQLayoutUnit(px: px)
        }
        return CQLayoutUnit(px: raw * metrics.resolveLengthUnitFactor(unit, applyZoomToAbsolute: false))
    default:
        return nil
    }
}

private func cqEvaluateLengthComparison(
    unzoomedSize: CQLayoutUnit,
    comparison: CQComparison?,
    side: CQBoundSide,
    metrics: CQConversionMetrics
) -> CQEvaluationResult {
    guard let comparison else {
        return .trueResult
    }
    guard let exprSize = cqResolveLengthBound(comparison.value, metrics: metrics) else {
        return .unknown
    }
    let lhs = (side == .left) ? exprSize : unzoomedSize
    let rhs = (side == .left) ? unzoomedSize : exprSize
    return cqToEvaluationResult(cqCompare(comparison.op, lhs, rhs))
}

func cqEvaluateLengthFeature(
    _ feature: CQFeature,
    unzoomedLength: CQLayoutUnit,
    metrics: CQConversionMetrics
) -> CQEvaluationResult {
    if feature.leftComparison == nil && feature.rightComparison == nil {
        return cqToEvaluationResult(unzoomedLength.rawValue != 0)
    }
    let leftResult = cqEvaluateLengthComparison(
        unzoomedSize: unzoomedLength,
        comparison: feature.leftComparison,
        side: .left,
        metrics: metrics
    )
    let rightResult = cqEvaluateLengthComparison(
        unzoomedSize: unzoomedLength,
        comparison: feature.rightComparison,
        side: .right,
        metrics: metrics
    )
    return cqCombineBounds(leftResult, rightResult)
}

private func cqResolveRatioPart(_ part: CQRatioPart, metrics: CQConversionMetrics) -> Double? {
    switch part {
    case .number(let v):
        return v >= 0.0 ? v : nil
    case .calc(let expr):
        guard let v = cqEvaluateCalcExpr(expr, metrics: metrics, applyZoomToAbsoluteLengths: false),
            !v.isNaN
        else {
            return nil
        }
        return max(v, 0.0)
    }
}

private func cqEvaluateRatioComparison(
    widthPx: Double,
    heightPx: Double,
    comparison: CQComparison?,
    side: CQBoundSide,
    metrics: CQConversionMetrics
) -> CQEvaluationResult {
    guard let comparison else {
        return .trueResult
    }
    guard case .ratio(let ratio) = comparison.value,
        let num = cqResolveRatioPart(ratio.numerator, metrics: metrics),
        let den = cqResolveRatioPart(ratio.denominator, metrics: metrics)
    else {
        return .unknown
    }
    let compA = (den != 0.0) ? (heightPx * num) : 1.0
    let compB = (den != 0.0) ? (widthPx * den) : 0.0
    let lhs = (side == .left) ? compA : compB
    let rhs = (side == .left) ? compB : compA
    return cqToEvaluationResult(cqCompare(comparison.op, lhs, rhs))
}

func cqEvaluateRatioFeature(
    _ feature: CQFeature,
    widthPx: Double,
    heightPx: Double,
    metrics: CQConversionMetrics
) -> CQEvaluationResult {
    if feature.leftComparison == nil && feature.rightComparison == nil {
        return cqToEvaluationResult(widthPx != 0.0)
    }
    let leftResult = cqEvaluateRatioComparison(
        widthPx: widthPx,
        heightPx: heightPx,
        comparison: feature.leftComparison,
        side: .left,
        metrics: metrics
    )
    let rightResult = cqEvaluateRatioComparison(
        widthPx: widthPx,
        heightPx: heightPx,
        comparison: feature.rightComparison,
        side: .right,
        metrics: metrics
    )
    return cqCombineBounds(leftResult, rightResult)
}

func cqEvaluateIdentifierFeature(_ feature: CQFeature, currentKeyword: Swift.String) -> CQEvaluationResult {
    guard let right = feature.rightComparison else {
        return cqToEvaluationResult(currentKeyword != "none" && currentKeyword != "no-preference")
    }
    guard case .keyword(let expected) = right.value else {
        return .falseResult
    }
    return cqToEvaluationResult(expected == currentKeyword)
}

func cqEvaluateScrollStateDirectionFeature(
    _ feature: CQFeature,
    directions: CQRectEdgesBool,
    writingMode: CQWritingMode
) -> CQEvaluationResult {
    func towardAxis(_ axis: CQBoxAxis) -> Bool {
        switch axis {
        case .horizontal:
            directions.left || directions.right
        case .vertical:
            directions.top || directions.bottom
        }
    }

    let anyDirection = directions.any
    guard let right = feature.rightComparison else {
        return cqToEvaluationResult(anyDirection)
    }
    guard case .keyword(let requested) = right.value else {
        return .falseResult
    }
    switch requested {
    case "none":
        return cqToEvaluationResult(!anyDirection)
    case "top":
        return cqToEvaluationResult(directions.top)
    case "right":
        return cqToEvaluationResult(directions.right)
    case "bottom":
        return cqToEvaluationResult(directions.bottom)
    case "left":
        return cqToEvaluationResult(directions.left)
    case "block-start":
        return cqToEvaluationResult(directions.at(writingMode.mapBlockStart()))
    case "block-end":
        return cqToEvaluationResult(directions.at(writingMode.mapBlockEnd()))
    case "inline-start":
        return cqToEvaluationResult(directions.at(writingMode.mapInlineStart()))
    case "inline-end":
        return cqToEvaluationResult(directions.at(writingMode.mapInlineEnd()))
    case "x":
        return cqToEvaluationResult(towardAxis(.horizontal))
    case "y":
        return cqToEvaluationResult(towardAxis(.vertical))
    case "block":
        return cqToEvaluationResult(towardAxis(writingMode.blockAxis))
    case "inline":
        return cqToEvaluationResult(towardAxis(writingMode.inlineAxis))
    default:
        return .falseResult
    }
}

private enum CQStyleRangeCategory: UInt8, Equatable {
    case number = 0
    case length = 1
    case percentage = 2
    case angle = 3
    case time = 4
    case frequency = 5
    case resolution = 6
}

private struct CQStyleRangeValue: Equatable {
    let category: CQStyleRangeCategory
    let canonicalValue: Double
    let isUnitlessZero: Bool
}

private func cqStyleRangeValuesShareCategory(_ operands: [CQStyleRangeValue?]) -> Bool {
    var category: CQStyleRangeCategory?
    var hasUnitlessZero = false
    for item in operands {
        guard let val = item else {
            continue
        }
        if val.isUnitlessZero {
            hasUnitlessZero = true
            continue
        }
        if let existing = category {
            if existing != val.category {
                return false
            }
        } else {
            category = val.category
        }
    }
    if hasUnitlessZero, let category, category != .number && category != .length {
        return false
    }
    return true
}

private func cqEvaluateStyleRangeTokens(
    _ tokens: [CQToken],
    metrics: CQConversionMetrics
) -> CQStyleRangeValue? {
    var cursor = CQTokenCursor(tokens)
    cursor.consumeWhitespace()
    cursor.trimTrailingWhitespace()
    guard !cursor.atEnd else {
        return nil
    }

    if var sub = Optional(cursor),
        let (expr, kind) = cqConsumeTopLevelMathFunction(&sub, treeCountingAllowed: metrics.treeCountingEnabled)
    {
        sub.consumeWhitespace()
        if sub.atEnd {
            guard let val = cqEvaluateCalcExpr(expr, metrics: metrics, applyZoomToAbsoluteLengths: true),
                val.isFinite
            else {
                return nil
            }
            switch kind {
            case .number:
                return CQStyleRangeValue(category: .number, canonicalValue: val, isUnitlessZero: val == 0.0)
            case .length:
                return CQStyleRangeValue(category: .length, canonicalValue: val, isUnitlessZero: false)
            case .percentage:
                return CQStyleRangeValue(category: .percentage, canonicalValue: val, isUnitlessZero: false)
            case .angle:
                return CQStyleRangeValue(category: .angle, canonicalValue: val, isUnitlessZero: false)
            case .time:
                return CQStyleRangeValue(category: .time, canonicalValue: val, isUnitlessZero: false)
            case .frequency:
                return CQStyleRangeValue(category: .frequency, canonicalValue: val, isUnitlessZero: false)
            case .resolution:
                return CQStyleRangeValue(category: .resolution, canonicalValue: val, isUnitlessZero: false)
            case .lengthPercentage:
                return nil
            }
        }
    }

    guard let single = cursor.consume() else {
        return nil
    }
    cursor.consumeWhitespace()
    guard cursor.atEnd else {
        return nil
    }
    switch single {
    case .number(let v, _, _):
        return CQStyleRangeValue(category: .number, canonicalValue: v, isUnitlessZero: v == 0.0)
    case .percentage(let p, _):
        return CQStyleRangeValue(category: .percentage, canonicalValue: p, isUnitlessZero: false)
    case .dimension(let v, _, let rawUnit, _):
        let lower = cqAsciiLowercase(rawUnit)
        if let lenUnit = CQLengthUnit(lowercaseUnit: lower) {
            let px = v * metrics.resolveLengthUnitFactor(lenUnit, applyZoomToAbsolute: true)
            return CQStyleRangeValue(category: .length, canonicalValue: px, isUnitlessZero: false)
        }
        if let angUnit = CQAngleUnit(rawValue: lower) {
            return CQStyleRangeValue(
                category: .angle,
                canonicalValue: v * angUnit.canonicalDegreesFactor,
                isUnitlessZero: false
            )
        }
        if let timeUnit = CQTimeUnit(rawValue: lower) {
            return CQStyleRangeValue(
                category: .time,
                canonicalValue: v * timeUnit.canonicalSecondsFactor,
                isUnitlessZero: false
            )
        }
        if let freqUnit = CQFrequencyUnit(rawValue: lower) {
            return CQStyleRangeValue(
                category: .frequency,
                canonicalValue: v * freqUnit.canonicalHertzFactor,
                isUnitlessZero: false
            )
        }
        if let resUnit = CQResolutionUnit(rawValue: lower) {
            return CQStyleRangeValue(
                category: .resolution,
                canonicalValue: v * resUnit.canonicalDppxFactor,
                isUnitlessZero: false
            )
        }
        return nil
    default:
        return nil
    }
}

func cqEvaluateFeature(
    _ feature: CQFeature,
    context: borrowing CQFeatureEvaluationContext
) -> CQEvaluationResult {
    switch feature.schemaKind {
    case .none, .style:
        return .unknown
    case .width,
        .height,
        .inlineSize,
        .blockSize,
        .aspectRatio,
        .orientation:
        guard
            context.hasRenderBox,
            context.hasParentInRenderTree,
            context.hasEligibleContainmentForSizeQuery
        else {
            return .unknown
        }
        let zoom = context.metrics.usedZoom
        let physical = context.physicalSize
        let logical = cqComputeQueryContainerLogicalSize(
            physicalSize: physical,
            isHorizontalWritingMode: context.writingMode.isHorizontal
        )
        switch feature.schemaKind {
        case .width:
            return cqEvaluateLengthFeature(
                feature,
                unzoomedLength: physical.width.unapplyingZoom(zoom),
                metrics: context.metrics
            )
        case .height:
            return cqEvaluateLengthFeature(
                feature,
                unzoomedLength: physical.height.unapplyingZoom(zoom),
                metrics: context.metrics
            )
        case .inlineSize:
            return cqEvaluateLengthFeature(
                feature,
                unzoomedLength: logical.width.unapplyingZoom(zoom),
                metrics: context.metrics
            )
        case .blockSize:
            return cqEvaluateLengthFeature(
                feature,
                unzoomedLength: logical.height.unapplyingZoom(zoom),
                metrics: context.metrics
            )
        case .aspectRatio:
            return cqEvaluateRatioFeature(
                feature,
                widthPx: physical.width.doublePx,
                heightPx: physical.height.doublePx,
                metrics: context.metrics
            )
        case .orientation:
            let isPortrait = physical.height >= physical.width
            return cqEvaluateIdentifierFeature(
                feature,
                currentKeyword: isPortrait ? "portrait" : "landscape"
            )
        default:
            return .unknown
        }
    case .scrollable:
        return cqEvaluateScrollStateDirectionFeature(
            feature,
            directions: context.scrollState.scrollableEdges,
            writingMode: context.writingMode
        )
    case .scrolled:
        return cqEvaluateScrollStateDirectionFeature(
            feature,
            directions: context.scrollState.scrolledDirections,
            writingMode: context.writingMode
        )
    case .stuck,
        .snapped:
        return .falseResult
    }
}

enum CQIfConditionResult: UInt8, Equatable {
    case trueResult = 0
    case falseResult = 1
    case invalid = 2
}

private func cqSwiftString(from wtfString: borrowing WTF.String) -> Swift.String {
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

private func cqConditionContainsStyleFeature(_ condition: CQCondition) -> Bool {
    for q in condition.queries {
        switch q {
        case .condition(let sub):
            if cqConditionContainsStyleFeature(sub) {
                return true
            }
        case .feature(let f):
            if f.schemaKind == .style || f.functionName == "style" {
                return true
            }
        case .generalEnclosed:
            break
        }
    }
    return false
}

let cqFlagNeedsWidth: UInt16 = 1 << 0
let cqFlagNeedsHeight: UInt16 = 1 << 1
let cqFlagNeedsElemFont: UInt16 = 1 << 2
let cqFlagNeedsFontMetrics: UInt16 = 1 << 3
let cqFlagNeedsViewportVariants: UInt16 = 1 << 4
let cqFlagNeedsZoom: UInt16 = 1 << 5
let cqFlagNeedsInlineSize: UInt16 = 1 << 6
let cqFlagNeedsParentStyle: UInt16 = 1 << 7
let cqFlagNeedsRootOrViewport: UInt16 = 1 << 8
let cqFlagNeedsScrollState: UInt16 = 1 << 9
let cqFlagNeedsContainerUnits: UInt16 = 1 << 10
let cqFlagNeedsTreeCounting: UInt16 = 1 << 11
let cqFlagNeedsBlockSize: UInt16 = 1 << 12
let cqFlagNeedsRootFont: UInt16 = 1 << 13

private final class CompiledCQEntry: Sendable {
    let condition: CQCondition
    let customPropertyNames: [Swift.String]
    let text: Swift.String
    let envMask: UInt16

    init(
        condition: CQCondition,
        customPropertyNames: [Swift.String],
        text: Swift.String,
        envMask: UInt16
    ) {
        self.condition = condition
        self.customPropertyNames = customPropertyNames
        self.text = text
        self.envMask = envMask
    }
}

@inline(always)
private func cqFastHash(_ text: Swift.String) -> UInt32 {
    let span = text.utf8Span.span
    var hash: UInt32 = 2_166_136_261
    for i in span.indices {
        hash = (hash ^ UInt32(span[i])) &* 16_777_619
    }
    return hash != 0 ? hash : 1
}

private struct CompiledCQSlot: Sendable {
    var hint: UInt32 = 0
    var textHash: UInt32 = 0
    var parserFlags: UInt8 = 0
    var entry: CompiledCQEntry?
}

private struct CompiledCQRegistry: Sendable {
    static let numSets = 1024
    static let ways = 4
    static let capacity = numSets * ways
    static let setMask: UInt32 = 1023
    static let slotMask: UInt32 = 4095
    static let validHintBit: UInt32 = 1 << 28
    static let maxTextUTF8Length = 512

    var slots: [CompiledCQSlot] = []
    var epochSeed: UInt32 = 1
    var evictHand: UInt8 = 0

    @inline(always)
    func lookupByHint(_ hint: UInt32, parserFlags: UInt8) -> CompiledCQEntry? {
        guard (hint & Self.validHintBit) != 0, slots.count == Self.capacity else {
            return nil
        }
        let slot = slots[Int(hint & Self.slotMask)]
        guard slot.hint == hint, parserFlags == 0xFF || slot.parserFlags == parserFlags else {
            return nil
        }
        return slot.entry
    }

    func lookupByText(
        textHash: UInt32,
        parserFlags: UInt8,
        text: Swift.String
    ) -> CompiledCQEntry? {
        guard textHash != 0, slots.count == Self.capacity else {
            return nil
        }
        let setBase = Int((textHash ^ (textHash >> 12) ^ UInt32(parserFlags)) & Self.setMask) << 2
        for way in 0..<Self.ways {
            let slot = slots[setBase + way]
            if slot.textHash == textHash, slot.parserFlags == parserFlags,
                let entry = slot.entry, entry.text == text
            {
                return entry
            }
        }
        return nil
    }

    mutating func store(
        textHash: UInt32,
        parserFlags: UInt8,
        entry: CompiledCQEntry
    ) -> UInt32 {
        let utf8Len = entry.text.utf8Span.span.count
        guard utf8Len > 0, utf8Len <= Self.maxTextUTF8Length else {
            return 0
        }
        if slots.isEmpty {
            slots = Array(repeating: CompiledCQSlot(), count: Self.capacity)
        }
        let setBase = Int((textHash ^ (textHash >> 12) ^ UInt32(parserFlags)) & Self.setMask) << 2
        var targetWay = -1
        for way in 0..<Self.ways {
            let slot = slots[setBase + way]
            if slot.textHash == textHash, slot.parserFlags == parserFlags,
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
        slots[slotIndex] = CompiledCQSlot(
            hint: hint,
            textHash: textHash,
            parserFlags: parserFlags,
            entry: entry
        )
        return hint
    }

    mutating func clear() {
        slots = []
        epochSeed = (epochSeed >= 0xFFFF) ? 1 : (epochSeed &+ 1)
    }
}

private let compiledCQRegistry = Mutex(CompiledCQRegistry())
private let compiledCQStylePropsRegistry = Mutex<[[Swift.String]]>([])

func clearCompiledCQRegistry() {
    compiledCQRegistry.withLock {
        $0.clear()
    }
    compiledCQStylePropsRegistry.withLock {
        $0.removeAll(keepingCapacity: false)
    }
}

private func cqEncodeInlineCustomPropSuffix(_ suffix: Span<UInt8>) -> UInt32? {
    guard suffix.count >= 1, suffix.count <= 5 else { return nil }
    var packed: UInt32 = 0x8000_0000
    for i in 0..<suffix.count {
        let b = suffix[i]
        let sym: UInt32
        if b >= 0x61 && b <= 0x7A {
            sym = UInt32(b - 0x61 + 1)
        } else if b >= 0x41 && b <= 0x5A {
            sym = UInt32(b - 0x41 + 27)
        } else if b >= 0x30 && b <= 0x39 {
            sym = UInt32(b - 0x30 + 53)
        } else if b == 0x2D {
            sym = 63
        } else {
            return nil
        }
        packed |= sym << (i * 6)
    }
    return packed
}

private func cqDecodeInlineCustomPropHint(_ hint: UInt32) -> [Swift.String]? {
    guard (hint & 0xC000_0000) == 0x8000_0000 else { return nil }
    var bytes: [UInt8] = [0x2D, 0x2D]
    bytes.reserveCapacity(7)
    for i in 0..<5 {
        let sym = UInt8((hint >> (i * 6)) & 0x3F)
        if sym == 0 { break }
        if sym <= 26 {
            bytes.append(0x61 + sym - 1)
        } else if sym <= 52 {
            bytes.append(0x41 + sym - 27)
        } else if sym <= 62 {
            bytes.append(0x30 + sym - 53)
        } else {
            bytes.append(0x2D)
        }
    }
    guard bytes.count > 2 else { return nil }
    return [Swift.String(decoding: bytes, as: Unicode.UTF8.self)]
}

private func cqStoreStylePropNamesHint(_ names: [Swift.String]) -> UInt32 {
    guard !names.isEmpty else { return 0 }
    if names.count == 1 {
        let span = names[0].utf8Span.span
        if span.count >= 3, span.count <= 7, span[0] == 0x2D, span[1] == 0x2D,
            let inlineHint = cqEncodeInlineCustomPropSuffix(span.extracting(2..<span.count))
        {
            return inlineHint
        }
    }
    return compiledCQStylePropsRegistry.withLock { list in
        if let existing = list.firstIndex(of: names) {
            return 0xC000_0000 | UInt32(existing)
        }
        if list.count >= 4096 {
            list.removeAll(keepingCapacity: true)
        }
        let idx = list.count
        list.append(names)
        return 0xC000_0000 | UInt32(idx)
    }
}

@inline(always)
private func lookupCompiledCQByHint(
    _ hint: UInt32,
    parserFlags: UInt8
) -> CompiledCQEntry? {
    compiledCQRegistry.withLock {
        $0.lookupByHint(hint, parserFlags: parserFlags)
    }
}

private func lookupCompiledCQCondition(
    _ condStr: Swift.String,
    parserFlags: UInt8
) -> CompiledCQEntry? {
    let utf8Len = condStr.utf8Span.span.count
    guard utf8Len > 0, utf8Len <= CompiledCQRegistry.maxTextUTF8Length else {
        return nil
    }
    let hash = cqFastHash(condStr)
    return compiledCQRegistry.withLock {
        $0.lookupByText(textHash: hash, parserFlags: parserFlags, text: condStr)
    }
}

@discardableResult
private func storeCompiledCQCondition(
    parserFlags: UInt8,
    entry: CompiledCQEntry
) -> UInt32 {
    let utf8Len = entry.text.utf8Span.span.count
    guard utf8Len > 0, utf8Len <= CompiledCQRegistry.maxTextUTF8Length else {
        return 0
    }
    let hash = cqFastHash(entry.text)
    return compiledCQRegistry.withLock {
        $0.store(textHash: hash, parserFlags: parserFlags, entry: entry)
    }
}

private func classifyCQLengthUnit(_ unit: CQLengthUnit, into mask: inout UInt16) {
    switch unit {
    case .px, .cm, .mm, .q, .`in`, .pt, .pc:
        break
    case .em:
        mask |= cqFlagNeedsElemFont
    case .rem:
        mask |= cqFlagNeedsRootFont
    case .vw, .vh, .vmin, .vmax:
        mask |= cqFlagNeedsRootOrViewport
    case .ex, .cap, .ch, .ic, .lh:
        mask |= cqFlagNeedsFontMetrics | cqFlagNeedsElemFont
    case .rex, .rcap, .rch, .ric, .rlh:
        mask |= cqFlagNeedsFontMetrics | cqFlagNeedsRootFont
    case .vi, .vb, .svw, .svh, .svi, .svb, .svmin, .svmax, .lvw, .lvh, .lvi, .lvb, .lvmin, .lvmax,
        .dvw, .dvh, .dvi, .dvb, .dvmin, .dvmax:
        mask |= cqFlagNeedsViewportVariants | cqFlagNeedsRootOrViewport
    case .cqw, .cqh, .cqi, .cqb, .cqmin, .cqmax:
        mask |= cqFlagNeedsContainerUnits
    }
}

private func classifyCQTokensEnv(_ tokens: [CQToken], into mask: inout UInt16) {
    for tok in tokens {
        switch tok {
        case .dimension(_, _, let rawUnit, _):
            if let unit = CQLengthUnit(lowercaseUnit: cqAsciiLowercase(rawUnit)) {
                classifyCQLengthUnit(unit, into: &mask)
            }
        case .function(let fnName):
            let lower = cqAsciiLowercase(fnName)
            if lower == "sibling-index" || lower == "sibling-count" {
                mask |= cqFlagNeedsTreeCounting
            }
        default:
            break
        }
    }
}

private func classifyCQCalcUnits(_ expr: CQCalcExpr, into mask: inout UInt16) {
    switch expr {
    case .length(_, let unit):
        classifyCQLengthUnit(unit, into: &mask)
    case .siblingIndex, .siblingCount:
        mask |= cqFlagNeedsTreeCounting
    case .negate(let sub), .abs(let sub), .sign(let sub):
        classifyCQCalcUnits(sub, into: &mask)
    case .add(let a, let b), .subtract(let a, let b), .multiply(let a, let b), .divide(let a, let b):
        classifyCQCalcUnits(a, into: &mask)
        classifyCQCalcUnits(b, into: &mask)
    case .min(let items), .max(let items):
        for item in items {
            classifyCQCalcUnits(item, into: &mask)
        }
    case .clamp(let lo, let val, let hi):
        if let lo {
            classifyCQCalcUnits(lo, into: &mask)
        }
        classifyCQCalcUnits(val, into: &mask)
        if let hi {
            classifyCQCalcUnits(hi, into: &mask)
        }
    default:
        break
    }
}

private func classifyCQValueEnv(_ value: CQValue?, into mask: inout UInt16) {
    guard let value else { return }
    switch value {
    case .length(_, let unit, let calc):
        classifyCQLengthUnit(unit, into: &mask)
        if let calc { classifyCQCalcUnits(calc, into: &mask) }
    case .integer(_, let calc), .number(_, let calc), .resolution(_, _, let calc):
        if let calc { classifyCQCalcUnits(calc, into: &mask) }
    case .ratio(let r):
        if case .calc(let c1) = r.numerator { classifyCQCalcUnits(c1, into: &mask) }
        if case .calc(let c2) = r.denominator { classifyCQCalcUnits(c2, into: &mask) }
    case .customProperty(let cp):
        if cp.cssWideKeyword == "inherit" || cp.cssWideKeyword == "unset" {
            mask |= cqFlagNeedsParentStyle
        }
        if !cp.hasSubstitutionFunction && cqBareCustomPropertyName(cp.tokens[...]) == nil {
            classifyCQTokensEnv(cp.tokens, into: &mask)
        }
    case .keyword:
        break
    }
}

private func classifyCQConditionEnv(_ condition: CQCondition, into mask: inout UInt16) {
    for q in condition.queries {
        switch q {
        case .condition(let sub):
            classifyCQConditionEnv(sub, into: &mask)
        case .feature(let f):
            classifyCQValueEnv(f.leftComparison?.value, into: &mask)
            classifyCQValueEnv(f.rightComparison?.value, into: &mask)
            classifyCQValueEnv(f.subject, into: &mask)
            switch f.schemaKind {
            case .width:
                mask |= cqFlagNeedsWidth
            case .height:
                mask |= cqFlagNeedsHeight
            case .inlineSize:
                mask |= cqFlagNeedsInlineSize
            case .blockSize:
                mask |= cqFlagNeedsBlockSize
            case .aspectRatio, .orientation:
                mask |= cqFlagNeedsWidth | cqFlagNeedsHeight
            case .style:
                if f.syntax == .range {
                    mask |= cqFlagNeedsZoom
                }
            case .scrollable, .scrolled, .stuck, .snapped:
                mask |= cqFlagNeedsScrollState
            case .none:
                break
            }
        case .generalEnclosed:
            break
        }
    }
}

@inline(always)
private func cqFlipCmp(_ op: CQComparisonOperator) -> UInt8? {
    switch op {
    case .lessThan: return CompiledQueryOpcode.cmpGreaterThan
    case .lessThanOrEqual: return CompiledQueryOpcode.cmpGreaterThanOrEqual
    case .equal: return CompiledQueryOpcode.cmpEqual
    case .greaterThan: return CompiledQueryOpcode.cmpLessThan
    case .greaterThanOrEqual: return CompiledQueryOpcode.cmpLessThanOrEqual
    case .none: return nil
    }
}

@inline(always)
private func cqDirectCmp(_ op: CQComparisonOperator) -> UInt8? {
    switch op {
    case .lessThan: return CompiledQueryOpcode.cmpLessThan
    case .lessThanOrEqual: return CompiledQueryOpcode.cmpLessThanOrEqual
    case .equal: return CompiledQueryOpcode.cmpEqual
    case .greaterThan: return CompiledQueryOpcode.cmpGreaterThan
    case .greaterThanOrEqual: return CompiledQueryOpcode.cmpGreaterThanOrEqual
    case .none: return nil
    }
}

private func cqOpcodeForFeatureKind(_ kind: CQFeatureKind) -> UInt8? {
    switch kind {
    case .width: return CompiledQueryOpcode.width
    case .height: return CompiledQueryOpcode.height
    case .inlineSize: return CompiledQueryOpcode.inlineSize
    case .blockSize: return CompiledQueryOpcode.blockSize
    case .orientation: return CompiledQueryOpcode.orientation
    case .aspectRatio: return CompiledQueryOpcode.aspectRatio
    default: return nil
    }
}

private func cqFeatureCodeForKind(_ kind: CQFeatureKind) -> UInt8? {
    switch kind {
    case .width: return GenericMQFeatureId.width.rawValue
    case .height: return GenericMQFeatureId.height.rawValue
    case .inlineSize: return CompiledQueryFormatMeta.featureInlineSize
    case .blockSize: return CompiledQueryFormatMeta.featureBlockSize
    case .orientation: return GenericMQFeatureId.orientation.rawValue
    case .aspectRatio: return GenericMQFeatureId.aspectRatio.rawValue
    default: return nil
    }
}

private func encodeCQValueForRPN(_ value: CQValue, kind: CQFeatureKind) -> EncodedRPNValue? {
    switch kind {
    case .width, .height, .inlineSize, .blockSize:
        switch value {
        case .integer(let raw, nil):
            return raw == 0
                ? EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: 0.0, origUnit: CompiledQueryFormatMeta.origUnitNumber)
                : nil
        case .number(let raw, nil):
            return raw == 0.0
                ? EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: 0.0, origUnit: CompiledQueryFormatMeta.origUnitNumber)
                : nil
        case .length(let v, let unit, nil) where !v.isNaN:
            switch unit {
            case .px: return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitPx)
            case .cm: return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v * (96.0 / 2.54), origUnit: CompiledQueryFormatMeta.origUnitLossy)
            case .mm: return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v * (96.0 / 25.4), origUnit: CompiledQueryFormatMeta.origUnitLossy)
            case .q: return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v * (96.0 / 101.6), origUnit: CompiledQueryFormatMeta.origUnitLossy)
            case .`in`: return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v * 96.0, origUnit: CompiledQueryFormatMeta.origUnitLossy)
            case .pt: return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v * (96.0 / 72.0), origUnit: CompiledQueryFormatMeta.origUnitLossy)
            case .pc: return EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v * 16.0, origUnit: CompiledQueryFormatMeta.origUnitLossy)
            case .em: return EncodedRPNValue(unit: CompiledQueryOpcode.unitEm, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitEm)
            case .rem: return EncodedRPNValue(unit: CompiledQueryOpcode.unitRem, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitRem)
            case .vw: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVw, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVw)
            case .vh: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVh, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVh)
            case .vmin: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVmin, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVmin)
            case .vmax: return EncodedRPNValue(unit: CompiledQueryOpcode.unitVmax, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVmax)
            case .cqw: return EncodedRPNValue(unit: CompiledQueryOpcode.unitCqw, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqw)
            case .cqh: return EncodedRPNValue(unit: CompiledQueryOpcode.unitCqh, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqh)
            case .cqi: return EncodedRPNValue(unit: CompiledQueryOpcode.unitCqi, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqi)
            case .cqb: return EncodedRPNValue(unit: CompiledQueryOpcode.unitCqb, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqb)
            case .cqmin: return EncodedRPNValue(unit: CompiledQueryOpcode.unitCqmin, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqmin)
            case .cqmax: return EncodedRPNValue(unit: CompiledQueryOpcode.unitCqmax, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqmax)
            default: return nil
            }
        default:
            return nil
        }
    case .orientation:
        guard case .keyword(let kw) = value else { return nil }
        if kw == "portrait" {
            return EncodedRPNValue(unit: CompiledQueryOpcode.unitIdent, aux: WebCore.CSSValueID.Portrait.rawValue, reserved: 0, scalar: 0.0, origUnit: CompiledQueryFormatMeta.origUnitIdent)
        }
        if kw == "landscape" {
            return EncodedRPNValue(unit: CompiledQueryOpcode.unitIdent, aux: WebCore.CSSValueID.Landscape.rawValue, reserved: 0, scalar: 0.0, origUnit: CompiledQueryFormatMeta.origUnitIdent)
        }
        return nil
    case .aspectRatio:
        guard case .ratio(let r) = value,
            case .number(let num) = r.numerator,
            case .number(let den) = r.denominator,
            !num.isNaN, !den.isNaN, num >= 0.0, den >= 0.0, den <= Double(UInt32.max)
        else {
            return nil
        }
        let denU32 = UInt32(den)
        guard Double(denU32) == den else { return nil }
        return EncodedRPNValue(unit: CompiledQueryOpcode.unitRatio, aux: 0, reserved: denU32, scalar: num, origUnit: CompiledQueryFormatMeta.origUnitNumber)
    default:
        return nil
    }
}

@inline(always)
private func cqIsSimpleIdentTailASCII(_ b: UInt8) -> Bool {
    (b >= 0x61 && b <= 0x7A) || (b >= 0x41 && b <= 0x5A)
        || (b >= 0x30 && b <= 0x39) || b == 0x2D || b == 0x5F
}

private func cqIsSimpleIdentASCII(_ bytes: Span<UInt8>) -> Bool {
    guard !bytes.isEmpty else { return false }
    if bytes.count == 1 && bytes[0] == 0x2D { return false }
    let b0 = bytes[0]
    if b0 >= 0x30 && b0 <= 0x39 { return false }
    if b0 == 0x2D && bytes.count >= 2 && bytes[1] >= 0x30 && bytes[1] <= 0x39 { return false }
    for i in bytes.indices where !cqIsSimpleIdentTailASCII(bytes[i]) {
        return false
    }
    return true
}

private func compileCQStyleFeatureToRPN(_ feat: CQFeature, into buf: inout CompiledQueryOpBuffer) -> Bool {
    guard feat.schemaKind == .style || feat.functionName == "style" else { return false }
    let pSpan = feat.name.utf8Span.span
    guard pSpan.count >= 3, pSpan.count <= 17, pSpan[0] == 0x2D, pSpan[1] == 0x2D else { return false }
    for i in 2..<pSpan.count where !cqIsSimpleIdentTailASCII(pSpan[i]) {
        return false
    }
    let hasOuter = (feat.functionName == "style")
    let propSuffix = pSpan.extracting(2..<pSpan.count)
    if feat.syntax == .boolean {
        let empty = InlineArray<1, UInt8>(repeating: 0)
        return packCompiledStyleOps(
            propSuffix: propSuffix,
            valBytes: empty.span.extracting(0..<0),
            isBoolean: true,
            hasOuterStyleFn: hasOuter,
            into: &buf
        )
    }
    guard
        feat.syntax == .plain,
        let right = feat.rightComparison,
        right.op == .equal,
        case .customProperty(let decl) = right.value,
        decl.tokens.count == 1,
        !decl.hasSubstitutionFunction
    else {
        return false
    }
    let vSpan = decl.cssText.utf8Span.span
    guard vSpan.count >= 1, vSpan.count <= 15 else { return false }
    switch decl.tokens[0] {
    case .ident(let idStr):
        guard (idStr == decl.cssText || decl.cssWideKeyword == decl.cssText), cqIsSimpleIdentASCII(vSpan) else {
            return false
        }
    case .number:
        for i in vSpan.indices where vSpan[i] >= 0x7F || vSpan[i] <= 0x20 {
            return false
        }
    default:
        return false
    }
    return packCompiledStyleOps(
        propSuffix: propSuffix,
        valBytes: vSpan,
        isBoolean: false,
        hasOuterStyleFn: hasOuter,
        into: &buf
    )
}
private func compileCQFeatureToRPN(
    _ feat: CQFeature,
    into buf: inout CompiledQueryOpBuffer
) -> Bool {
    if feat.schemaKind == .style || feat.functionName == "style" {
        return compileCQStyleFeatureToRPN(feat, into: &buf)
    }
    guard
        let opcode = cqOpcodeForFeatureKind(feat.schemaKind),
        let featureCode = cqFeatureCodeForKind(feat.schemaKind)
    else {
        return false
    }
    let hasLeft = (feat.leftComparison != nil && feat.leftComparison?.op != CQComparisonOperator.none)
    let hasRight = (feat.rightComparison != nil && feat.rightComparison?.op != CQComparisonOperator.none)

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
                isCQ: true,
                buf: &buf
            )
        )
    }

    if hasLeft, let left = feat.leftComparison {
        guard
            let cmp = cqFlipCmp(left.op),
            let enc = encodeCQValueForRPN(left.value, kind: feat.schemaKind)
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
                    isCQ: true,
                    buf: &buf
                )
            )
        else {
            return false
        }
    }

    if hasRight, let right = feat.rightComparison {
        guard
            let cmp = cqDirectCmp(right.op),
            let enc = encodeCQValueForRPN(right.value, kind: feat.schemaKind)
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
                    isCQ: true,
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

private func compileCQNodeToRPN(
    _ node: CQQueryInParens,
    into buf: inout CompiledQueryOpBuffer
) -> Bool {
    switch node {
    case .condition(let sub):
        guard compileCQConditionToRPN(sub, into: &buf) else { return false }
        let fnWrap: UInt8 = (sub.functionName == "style") ? 1 : ((sub.functionName == "scroll-state") ? 2 : 0)
        return buf.updateLastOp { CompiledQueryFormatMeta.addOuterParenWrap(&$0, fnWrapper: fnWrap) }
    case .feature(let feat):
        return compileCQFeatureToRPN(feat, into: &buf)
    case .generalEnclosed:
        return false
    }
}

private func compileCQConditionToRPN(
    _ cond: CQCondition,
    into buf: inout CompiledQueryOpBuffer
) -> Bool {
    guard !cond.queries.isEmpty else { return false }
    switch cond.logicalOperator {
    case .notOp:
        guard cond.queries.count == 1, compileCQNodeToRPN(cond.queries[0], into: &buf) else {
            return false
        }
        return buf.appendUnary(CompiledQueryOpcode.not)
    case .andOp, .orOp:
        let combOp = (cond.logicalOperator == .andOp) ? CompiledQueryOpcode.and : CompiledQueryOpcode.or
        for (idx, child) in cond.queries.enumerated() {
            guard compileCQNodeToRPN(child, into: &buf) else {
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

private func lookupFastCQSizeFeature(
    at idx: Int,
    allowMinMax: Bool,
    in reader: borrowing WebCore.CSSStringBuilderFacade
) -> (kind: CQFeatureKind, op: GenericMQComparisonOp)? {
    guard reader.type(idx) == QueryTokenCursor.tokIdent else { return nil }
    var buf = InlineArray<32, UInt8>(repeating: 0)
    guard let rawLen = QueryTokenCursor.readValueASCII(at: idx, in: reader, into: &buf) else { return nil }
    for i in 0..<rawLen {
        let b = buf[i]
        if b >= 0x41 && b <= 0x5A { buf[i] = b | 0x20 }
    }
    var start = 0
    var op: GenericMQComparisonOp = .equal
    if allowMinMax && rawLen > 4 && buf[3] == 0x2D && buf[0] == 0x6D {
        if buf[1] == 0x69 && buf[2] == 0x6E {
            start = 4
            op = .greaterThanOrEqual
        } else if buf[1] == 0x61 && buf[2] == 0x78 {
            start = 4
            op = .lessThanOrEqual
        }
    }
    let rem = rawLen - start
    switch rem {
    case 5:
        if buf[start] == 0x77 && buf[start + 1] == 0x69 && buf[start + 2] == 0x64
            && buf[start + 3] == 0x74 && buf[start + 4] == 0x68
        {
            return (.width, op)
        }
    case 6:
        if buf[start] == 0x68 && buf[start + 1] == 0x65 && buf[start + 2] == 0x69
            && buf[start + 3] == 0x67 && buf[start + 4] == 0x68 && buf[start + 5] == 0x74
        {
            return (.height, op)
        }
    case 10:
        if buf[start] == 0x62 && buf[start + 1] == 0x6C && buf[start + 2] == 0x6F
            && buf[start + 3] == 0x63 && buf[start + 4] == 0x6B && buf[start + 5] == 0x2D
            && buf[start + 6] == 0x73 && buf[start + 7] == 0x69 && buf[start + 8] == 0x7A && buf[start + 9] == 0x65
        {
            return (.blockSize, op)
        }
    case 11:
        if buf[start] == 0x69 && buf[start + 1] == 0x6E && buf[start + 2] == 0x6C
            && buf[start + 3] == 0x69 && buf[start + 4] == 0x6E && buf[start + 5] == 0x65
            && buf[start + 6] == 0x2D && buf[start + 7] == 0x73 && buf[start + 8] == 0x69
            && buf[start + 9] == 0x7A && buf[start + 10] == 0x65
        {
            return (.inlineSize, op)
        }
        if op == .equal && buf[start] == 0x6F && buf[start + 1] == 0x72 && buf[start + 2] == 0x69
            && buf[start + 3] == 0x65 && buf[start + 4] == 0x6E && buf[start + 5] == 0x74
            && buf[start + 6] == 0x61 && buf[start + 7] == 0x74 && buf[start + 8] == 0x69
            && buf[start + 9] == 0x6F && buf[start + 10] == 0x6E
        {
            return (.orientation, .equal)
        }
    case 12:
        if buf[start] == 0x61 && buf[start + 1] == 0x73 && buf[start + 2] == 0x70
            && buf[start + 3] == 0x65 && buf[start + 4] == 0x63 && buf[start + 5] == 0x74
            && buf[start + 6] == 0x2D && buf[start + 7] == 0x72 && buf[start + 8] == 0x61
            && buf[start + 9] == 0x74 && buf[start + 10] == 0x69 && buf[start + 11] == 0x6F
        {
            return (.aspectRatio, op)
        }
    default:
        break
    }
    return nil
}

private func consumeFastCQEncodedValue(
    _ cursor: inout QueryTokenCursor,
    kind: CQFeatureKind,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    envMask: inout UInt16
) -> FastQueryParseResult<EncodedRPNValue> {
    guard !cursor.atEnd else { return .failed }
    let t = reader.type(cursor.index)
    if t == QueryTokenCursor.tokFunction {
        return .fallback
    }
    switch kind {
    case .width, .height, .inlineSize, .blockSize:
        if t == QueryTokenCursor.tokNumber {
            guard reader.isIntegerNumber(cursor.index), reader.numericValue(cursor.index) == 0.0 else {
                return .failed
            }
            cursor.index += 1
            cursor.consumeWhitespace(in: reader)
            return .ok(EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: 0.0, origUnit: CompiledQueryFormatMeta.origUnitNumber))
        }
        guard t == QueryTokenCursor.tokDimension else { return .failed }
        var uBuf = InlineArray<32, UInt8>(repeating: 0)
        guard
            let uLen = QueryTokenCursor.readValueASCII(at: cursor.index, in: reader, into: &uBuf),
            let unit = GenericMQLengthUnit.fromUTF8(uBuf.span, start: 0, end: uLen)
        else {
            return .failed
        }
        let v = reader.numericValue(cursor.index)
        let enc: EncodedRPNValue
        switch unit {
        case .px: enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitPx, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitPx)
        case .em:
            envMask |= cqFlagNeedsElemFont
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitEm, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitEm)
        case .rem:
            envMask |= cqFlagNeedsRootFont
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitRem, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitRem)
        case .vw:
            envMask |= cqFlagNeedsRootOrViewport
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitVw, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVw)
        case .vh:
            envMask |= cqFlagNeedsRootOrViewport
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitVh, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVh)
        case .vmin:
            envMask |= cqFlagNeedsRootOrViewport
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitVmin, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVmin)
        case .vmax:
            envMask |= cqFlagNeedsRootOrViewport
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitVmax, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitVmax)
        case .cqw:
            envMask |= cqFlagNeedsContainerUnits
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitCqw, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqw)
        case .cqh:
            envMask |= cqFlagNeedsContainerUnits
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitCqh, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqh)
        case .cqi:
            envMask |= cqFlagNeedsContainerUnits
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitCqi, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqi)
        case .cqb:
            envMask |= cqFlagNeedsContainerUnits
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitCqb, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqb)
        case .cqmin:
            envMask |= cqFlagNeedsContainerUnits
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitCqmin, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqmin)
        case .cqmax:
            envMask |= cqFlagNeedsContainerUnits
            enc = EncodedRPNValue(unit: CompiledQueryOpcode.unitCqmax, aux: 0, reserved: 0, scalar: v, origUnit: CompiledQueryFormatMeta.origUnitCqmax)
        default:
            return .fallback
        }
        cursor.index += 1
        cursor.consumeWhitespace(in: reader)
        return .ok(enc)
    case .orientation:
        guard t == QueryTokenCursor.tokIdent else { return .failed }
        var kBuf = InlineArray<32, UInt8>(repeating: 0)
        guard
            let kLen = QueryTokenCursor.readValueASCII(at: cursor.index, in: reader, into: &kBuf),
            let kwId = MediaQueryKeywordTable.keywordIdFromUTF8(kBuf.span, start: 0, end: kLen),
            kwId == WebCore.CSSValueID.Portrait.rawValue || kwId == WebCore.CSSValueID.Landscape.rawValue
        else {
            return .failed
        }
        cursor.index += 1
        cursor.consumeWhitespace(in: reader)
        return .ok(EncodedRPNValue(unit: CompiledQueryOpcode.unitIdent, aux: kwId, reserved: 0, scalar: 0.0, origUnit: CompiledQueryFormatMeta.origUnitIdent))
    case .aspectRatio:
        guard t == QueryTokenCursor.tokNumber else { return .failed }
        let num = reader.numericValue(cursor.index)
        guard num >= 0 else { return .failed }
        var probe = cursor
        probe.index += 1
        probe.consumeWhitespace(in: reader)
        if !probe.atEnd && reader.type(probe.index) == QueryTokenCursor.tokDelimiter && reader.delimiter(probe.index) == 0x2F {
            probe.index += 1
            probe.consumeWhitespace(in: reader)
            if !probe.atEnd && reader.type(probe.index) == QueryTokenCursor.tokFunction { return .fallback }
            guard !probe.atEnd, reader.type(probe.index) == QueryTokenCursor.tokNumber else { return .failed }
            let den = reader.numericValue(probe.index)
            guard den >= 0, den <= Double(UInt32.max) else { return .fallback }
            let denU32 = UInt32(den)
            guard Double(denU32) == den else { return .fallback }
            probe.index += 1
            probe.consumeWhitespace(in: reader)
            cursor = probe
            return .ok(EncodedRPNValue(unit: CompiledQueryOpcode.unitRatio, aux: 0, reserved: denU32, scalar: num, origUnit: CompiledQueryFormatMeta.origUnitNumber))
        }
        cursor = probe
        return .ok(EncodedRPNValue(unit: CompiledQueryOpcode.unitRatio, aux: 0, reserved: 1, scalar: num, origUnit: CompiledQueryFormatMeta.origUnitNumber))
    default:
        return .failed
    }
}

private func applyCQSizeFeatureEnv(_ kind: CQFeatureKind, reqFlags: inout UInt8, envMask: inout UInt16) {
    reqFlags |= cqRequiredAxes(for: kind).rawValue & 0x0F
    switch kind {
    case .width: envMask |= cqFlagNeedsWidth
    case .height: envMask |= cqFlagNeedsHeight
    case .inlineSize: envMask |= cqFlagNeedsInlineSize
    case .blockSize: envMask |= cqFlagNeedsBlockSize
    case .orientation, .aspectRatio: envMask |= cqFlagNeedsWidth | cqFlagNeedsHeight
    default: break
    }
}

private func consumeFastCQSizeFeature(
    _ cursor: inout QueryTokenCursor,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    buf: inout CompiledQueryOpBuffer,
    reqFlags: inout UInt8,
    envMask: inout UInt16
) -> FastQueryParseResult<Void> {
    var plain = cursor
    if !plain.atEnd, let hit = lookupFastCQSizeFeature(at: plain.index, allowMinMax: true, in: reader),
        let opcode = cqOpcodeForFeatureKind(hit.kind),
        let featCode = cqFeatureCodeForKind(hit.kind)
    {
        plain.index += 1
        plain.consumeWhitespace(in: reader)
        if plain.atEnd {
            if hit.op == .equal {
                let boolEnc = EncodedRPNValue(unit: CompiledQueryOpcode.unitNone, aux: 0, reserved: 0, scalar: 0.0, origUnit: CompiledQueryFormatMeta.origUnitNone)
                guard buf.appendLeaf(makeCompiledLeafOp(opcode: opcode, cmp: CompiledQueryOpcode.cmpBoolean, featureCode: featCode, syntax: CompiledQueryFormatMeta.syntaxBoolean, enc: boolEnc, isCQ: true, buf: &buf)) else { return .fallback }
                applyCQSizeFeatureEnv(hit.kind, reqFlags: &reqFlags, envMask: &envMask)
                cursor = plain
                return .ok(())
            }
        } else if reader.type(plain.index) == QueryTokenCursor.tokColon {
            plain.index += 1
            plain.consumeWhitespace(in: reader)
            var localMask = envMask
            switch consumeFastCQEncodedValue(&plain, kind: hit.kind, in: reader, envMask: &localMask) {
            case .fallback: return .fallback
            case .ok(let enc) where plain.atEnd:
                guard let cmp = CompiledQueryOpcode.directCmp(hit.op) else { return .failed }
                let syntax: UInt8 = (hit.op == .greaterThanOrEqual) ? CompiledQueryFormatMeta.syntaxPlainMin : ((hit.op == .lessThanOrEqual) ? CompiledQueryFormatMeta.syntaxPlainMax : CompiledQueryFormatMeta.syntaxPlainEqual)
                guard buf.appendLeaf(makeCompiledLeafOp(opcode: opcode, cmp: cmp, featureCode: featCode, syntax: syntax, enc: enc, isCQ: true, buf: &buf)) else { return .fallback }
                envMask = localMask
                applyCQSizeFeatureEnv(hit.kind, reqFlags: &reqFlags, envMask: &envMask)
                cursor = plain
                return .ok(())
            default: break
            }
        }
    }

    var r = cursor
    if !r.atEnd && reader.type(r.index) == QueryTokenCursor.tokFunction { return .fallback }
    var foundKind: CQFeatureKind?
    var scan = r
    while !scan.atEnd {
        if let hit = lookupFastCQSizeFeature(at: scan.index, allowMinMax: false, in: reader) {
            foundKind = hit.kind
            break
        }
        scan.index += 1
    }
    guard let kind = foundKind, kind != .orientation,
        let opcode = cqOpcodeForFeatureKind(kind),
        let featCode = cqFeatureCodeForKind(kind)
    else {
        return .failed
    }

    var localMask = envMask
    var leftPair: (op: GenericMQComparisonOp, enc: EncodedRPNValue)?
    if r.index < scan.index {
        switch consumeFastCQEncodedValue(&r, kind: kind, in: reader, envMask: &localMask) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok(let lEnc):
            guard let lOp = r.consumeRangeOp(in: reader) else { return .failed }
            leftPair = (lOp, lEnc)
        }
    }
    guard r.index == scan.index else { return .failed }
    r.index += 1
    r.consumeWhitespace(in: reader)

    var rightPair: (op: GenericMQComparisonOp, enc: EncodedRPNValue)?
    if !r.atEnd {
        guard let rOp = r.consumeRangeOp(in: reader) else { return .failed }
        switch consumeFastCQEncodedValue(&r, kind: kind, in: reader, envMask: &localMask) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok(let rEnc): rightPair = (rOp, rEnc)
        }
    }
    guard r.atEnd, leftPair != nil || rightPair != nil else { return .failed }
    if let l = leftPair, let rt = rightPair, !GenericMQComparisonOp.isConsistentThreeWay(l.op, rt.op) { return .failed }
    if let l = leftPair {
        guard let cmp = CompiledQueryOpcode.flipCmp(l.op) else { return .failed }
        let syn = (rightPair != nil) ? CompiledQueryFormatMeta.syntaxRange3Left : CompiledQueryFormatMeta.syntaxRangeLeft
        guard buf.appendLeaf(makeCompiledLeafOp(opcode: opcode, cmp: cmp, featureCode: featCode, syntax: syn, enc: l.enc, isCQ: true, buf: &buf)) else { return .fallback }
    }
    if let rt = rightPair {
        guard let cmp = CompiledQueryOpcode.directCmp(rt.op) else { return .failed }
        let syn = (leftPair != nil) ? CompiledQueryFormatMeta.syntaxRange3Right : CompiledQueryFormatMeta.syntaxRangeRight
        guard buf.appendLeaf(makeCompiledLeafOp(opcode: opcode, cmp: cmp, featureCode: featCode, syntax: syn, enc: rt.enc, isCQ: true, buf: &buf)) else { return .fallback }
    }
    if leftPair != nil && rightPair != nil {
        guard buf.appendBinary(CompiledQueryOpcode.rangeAnd) else { return .fallback }
    }
    envMask = localMask
    applyCQSizeFeatureEnv(kind, reqFlags: &reqFlags, envMask: &envMask)
    cursor = r
    return .ok(())
}

private func cqIsMaybeWideKeyword(_ bytes: Span<UInt8>) -> Bool {
    switch bytes.count {
    case 5, 6, 7, 11, 12:
        let b0 = bytes[0] | 0x20
        return b0 == 0x69 || b0 == 0x75 || b0 == 0x72 || b0 == 0x64
    default:
        return false
    }
}

private func consumeFastCQStyleBlock(
    _ block: inout QueryTokenCursor,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    buf: inout CompiledQueryOpBuffer,
    reqFlags: inout UInt8,
    styleHint: inout UInt32
) -> FastQueryParseResult<Void> {
    block.consumeWhitespace(in: reader)
    guard !block.atEnd, reader.isDashedIdent(block.index) else { return .fallback }
    var pBuf = InlineArray<32, UInt8>(repeating: 0)
    guard let pTotal = QueryTokenCursor.readValueASCII(at: block.index, in: reader, into: &pBuf),
        pTotal >= 3, pTotal <= 7
    else {
        return .fallback
    }
    let propSuffix = pBuf.span.extracting(2..<pTotal)
    guard let encodedHint = cqEncodeInlineCustomPropSuffix(propSuffix) else {
        return .fallback
    }
    if styleHint != 0 && styleHint != encodedHint {
        return .fallback
    }
    block.index += 1
    block.consumeWhitespace(in: reader)
    if block.atEnd {
        let empty = InlineArray<1, UInt8>(repeating: 0)
        guard packCompiledStyleOps(propSuffix: propSuffix, valBytes: empty.span.extracting(0..<0), isBoolean: true, hasOuterStyleFn: true, into: &buf) else {
            return .fallback
        }
        styleHint = encodedHint
        reqFlags |= 0x10
        return .ok(())
    }
    guard reader.type(block.index) == QueryTokenCursor.tokColon else { return .fallback }
    block.index += 1
    block.consumeWhitespace(in: reader)
    block.trimTrailingWhitespace(in: reader)
    guard block.end - block.index == 1 else { return .fallback }
    let vIdx = block.index
    let vType = reader.type(vIdx)
    var vBuf = InlineArray<32, UInt8>(repeating: 0)
    let vLen: Int
    if vType == QueryTokenCursor.tokIdent {
        guard let l = QueryTokenCursor.readValueASCII(at: vIdx, in: reader, into: &vBuf), l >= 1, l <= 15 else {
            return .fallback
        }
        let vSpan = vBuf.span.extracting(0..<l)
        guard cqIsSimpleIdentASCII(vSpan), !cqIsMaybeWideKeyword(vSpan) else {
            return .fallback
        }
        vLen = l
    } else if vType == QueryTokenCursor.tokNumber {
        guard let l = QueryTokenCursor.readTextASCII(at: vIdx, in: reader, into: &vBuf), l >= 1, l <= 15 else {
            return .fallback
        }
        for i in 0..<l where vBuf[i] >= 0x7F || vBuf[i] <= 0x20 { return .fallback }
        vLen = l
    } else {
        return .fallback
    }
    guard packCompiledStyleOps(propSuffix: propSuffix, valBytes: vBuf.span.extracting(0..<vLen), isBoolean: false, hasOuterStyleFn: true, into: &buf) else {
        return .fallback
    }
    styleHint = encodedHint
    reqFlags |= 0x10
    return .ok(())
}

private func consumeFastCQQueryInParens(
    _ cursor: inout QueryTokenCursor,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    buf: inout CompiledQueryOpBuffer,
    reqFlags: inout UInt8,
    envMask: inout UInt16,
    styleHint: inout UInt32
) -> FastQueryParseResult<Void> {
    guard !cursor.atEnd else { return .failed }
    let t = reader.type(cursor.index)
    if t == QueryTokenCursor.tokFunction {
        guard reader.valueLength(cursor.index) == 5
            && (reader.valueCharacter(cursor.index, 0) | 0x20) == 0x73
            && (reader.valueCharacter(cursor.index, 1) | 0x20) == 0x74
            && (reader.valueCharacter(cursor.index, 2) | 0x20) == 0x79
            && (reader.valueCharacter(cursor.index, 3) | 0x20) == 0x6C
            && (reader.valueCharacter(cursor.index, 4) | 0x20) == 0x65
        else {
            return .fallback
        }
        var styleBlock = cursor.consumeBlock(in: reader)
        cursor.consumeWhitespace(in: reader)
        return consumeFastCQStyleBlock(&styleBlock, in: reader, buf: &buf, reqFlags: &reqFlags, styleHint: &styleHint)
    }
    guard t == QueryTokenCursor.tokLeftParen else { return .failed }
    let origBlock = cursor.consumeBlock(in: reader)
    cursor.consumeWhitespace(in: reader)
    var block = origBlock
    block.consumeWhitespace(in: reader)

    var featCursor = block
    switch consumeFastCQSizeFeature(&featCursor, in: reader, buf: &buf, reqFlags: &reqFlags, envMask: &envMask) {
    case .fallback: return .fallback
    case .ok: return .ok(())
    case .failed: break
    }

    let savedBuf = buf
    let savedFlags = reqFlags
    let savedMask = envMask
    let savedHint = styleHint
    var condCursor = block
    switch consumeFastCQCondition(
        &condCursor,
        requireEnd: true,
        in: reader,
        buf: &buf,
        reqFlags: &reqFlags,
        envMask: &envMask,
        styleHint: &styleHint
    ) {
    case .ok where condCursor.atEnd:
        guard buf.updateLastOp({ CompiledQueryFormatMeta.addOuterParenWrap(&$0) }) else { return .fallback }
        return .ok(())
    case .failed:
        buf = savedBuf
        reqFlags = savedFlags
        envMask = savedMask
        styleHint = savedHint
        return .fallback
    default:
        return .fallback
    }
}

private func consumeFastCQCondition(
    _ cursor: inout QueryTokenCursor,
    requireEnd: Bool,
    in reader: borrowing WebCore.CSSStringBuilderFacade,
    buf: inout CompiledQueryOpBuffer,
    reqFlags: inout UInt8,
    envMask: inout UInt16,
    styleHint: inout UInt32
) -> FastQueryParseResult<Void> {
    if cursor.isIdent3(reader, 0x6E, 0x6F, 0x74) {
        cursor.index += 1
        cursor.consumeWhitespace(in: reader)
        switch consumeFastCQQueryInParens(&cursor, in: reader, buf: &buf, reqFlags: &reqFlags, envMask: &envMask, styleHint: &styleHint) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok:
            if requireEnd && !cursor.atEnd { return .failed }
            guard buf.appendUnary(CompiledQueryOpcode.not) else { return .fallback }
            return .ok(())
        }
    }
    var count = 0
    var logicalOp: CQLogicalOperator = .andOp
    while !cursor.atEnd {
        if count > 0 {
            guard reader.type(cursor.index) == QueryTokenCursor.tokIdent else { break }
            let nextOp: CQLogicalOperator
            if cursor.isIdent3(reader, 0x61, 0x6E, 0x64) {
                nextOp = .andOp
            } else if cursor.isIdent2(reader, 0x6F, 0x72) {
                nextOp = .orOp
            } else {
                break
            }
            cursor.index += 1
            cursor.consumeWhitespace(in: reader)
            if count > 1 && logicalOp != nextOp { return .failed }
            logicalOp = nextOp
        }
        switch consumeFastCQQueryInParens(&cursor, in: reader, buf: &buf, reqFlags: &reqFlags, envMask: &envMask, styleHint: &styleHint) {
        case .fallback: return .fallback
        case .failed: return .failed
        case .ok: break
        }
        if count > 0 {
            let comb = (logicalOp == .andOp) ? CompiledQueryOpcode.and : CompiledQueryOpcode.or
            guard buf.appendBinary(comb) else { return .fallback }
        }
        count += 1
    }
    if requireEnd && !cursor.atEnd { return .failed }
    return count > 0 ? .ok(()) : .failed
}

private struct FastParsedCQItem {
    var flags: UInt8 = 0
    var hasName: Bool = false
    var opStart: UInt8 = 0
    var opCount: UInt8 = 0
    var envMask: UInt16 = 0
    var compiledHint: UInt32 = 0
    var nameTokenIndex: UInt32 = 0
}

private func classifyCQContainerNameToken(
    _ cursor: QueryTokenCursor,
    in reader: borrowing WebCore.CSSStringBuilderFacade
) -> Bool? {
    let idx = cursor.index
    let len = reader.valueLength(idx)
    switch len {
    case 2: return !cursor.isIdent2(reader, 0x6F, 0x72)
    case 3: return !cursor.isIdent3(reader, 0x61, 0x6E, 0x64) && !cursor.isIdent3(reader, 0x6E, 0x6F, 0x74)
    case 4: return !cursor.isIdent4(reader, 0x6E, 0x6F, 0x6E, 0x65)
    case 5, 6, 7, 11, 12:
        let b0 = reader.valueCharacter(idx, 0) | 0x20
        if b0 == 0x69 || b0 == 0x75 || b0 == 0x72 || b0 == 0x64 { return nil }
        return true
    default: return true
    }
}

private func tryFastParseContainerQueryIntoFacade(_ output: inout WebCore.CSSStringBuilderFacade) -> Bool {
    let tokCount = output.count()
    guard tokCount > 0 else { return false }
    var cursor = QueryTokenCursor(index: 0, end: tokCount)
    cursor.consumeWhitespace(in: output)
    guard !cursor.atEnd else { return false }

    var items = InlineArray<8, FastParsedCQItem>(repeating: FastParsedCQItem())
    var sharedOps = InlineArray<32, WebCore.MQ.CompiledQueryOp>(repeating: WebCore.MQ.CompiledQueryOp())
    var itemCount = 0
    var sharedOpsCount = 0

    while true {
        guard itemCount < 8, !cursor.atEnd else { return false }
        var hasName = false
        var nameIdx: UInt32 = 0
        if output.type(cursor.index) == QueryTokenCursor.tokIdent {
            guard let allowed = classifyCQContainerNameToken(cursor, in: output) else { return false }
            if allowed {
                hasName = true
                nameIdx = UInt32(cursor.index)
                cursor.index += 1
                cursor.consumeWhitespace(in: output)
            }
        }
        var opBuf = CompiledQueryOpBuffer()
        var reqFlags: UInt8 = 0
        var envMask: UInt16 = 0
        var styleHint: UInt32 = 0
        if cursor.atEnd || output.type(cursor.index) == QueryTokenCursor.tokComma {
            guard hasName else { return false }
            items[itemCount] = FastParsedCQItem(hasName: true, nameTokenIndex: nameIdx)
        } else {
            guard
                case .ok = consumeFastCQCondition(
                    &cursor,
                    requireEnd: false,
                    in: output,
                    buf: &opBuf,
                    reqFlags: &reqFlags,
                    envMask: &envMask,
                    styleHint: &styleHint
                ),
                cursor.atEnd || output.type(cursor.index) == QueryTokenCursor.tokComma,
                opBuf.stackDepth == 1,
                opBuf.canLazyFormat,
                let slice = appendOpBufferToShared(opBuf, into: &sharedOps, sharedCount: &sharedOpsCount)
            else {
                return false
            }
            items[itemCount] = FastParsedCQItem(
                flags: reqFlags,
                hasName: hasName,
                opStart: slice.start,
                opCount: slice.count,
                envMask: envMask,
                compiledHint: styleHint,
                nameTokenIndex: nameIdx
            )
        }
        itemCount += 1
        if cursor.atEnd { break }
        cursor.index += 1
        cursor.consumeWhitespace(in: output)
        if cursor.atEnd { return false }
    }

    let emptyAtom = WTF.AtomString()
    let totalCount = UInt32(itemCount)
    for i in 0..<itemCount {
        let it = items[i]
        for opIdx in Int(it.opStart)..<(Int(it.opStart) + Int(it.opCount)) {
            output.appendCompiledOp(sharedOps[opIdx])
        }
        let nameAtom = it.hasName ? output.tokenRangeAtom(it.nameTokenIndex, it.nameTokenIndex + 1, 5) : emptyAtom
        let packedMeta = UInt64(it.flags) | (UInt64(it.envMask) << 8) | (UInt64(it.compiledHint) << 32)
        _ = output.queryStep(packedMeta, totalCount, nameAtom)
    }
    return true
}

func parseContainerQueryIntoFacade(
    _ output: inout WebCore.CSSStringBuilderFacade,
    scrollStateEnabled: Bool,
    treeCountingEnabled: Bool = true
) {
    if tryFastParseContainerQueryIntoFacade(&output) {
        return
    }
    let emptyAtom = WTF.AtomString()
    let input = cqSwiftString(from: output.queryStep(0, UInt32.max, emptyAtom))
    guard
        let items = cqParseContainerQuery(
            input,
            scrollStateEnabled: scrollStateEnabled,
            treeCountingEnabled: treeCountingEnabled
        )
    else {
        return
    }
    let parserFlags: UInt8 = (scrollStateEnabled ? 1 : 0) | (treeCountingEnabled ? 2 : 0)
    let totalCount = UInt32(clamping: items.count)
    for item in items {
        var flags: UInt8 = item.requirements.sizeAxes.rawValue & 0x0F
        if cqConditionContainsStyleFeature(item.condition) {
            flags |= 0x10
        }
        if item.requirements.scrollState {
            flags |= 0x20
        }
        if item.containsUnknownFeature == .yes {
            flags |= 0x40
        }
        var compiledHint: UInt32 = 0
        var mask: UInt16 = 0
        if !item.condition.queries.isEmpty {
            classifyCQConditionEnv(item.condition, into: &mask)
            var opBuf = CompiledQueryOpBuffer()
            if item.containsUnknownFeature == .no
                && compileCQConditionToRPN(item.condition, into: &opBuf)
                && opBuf.stackDepth == 1
            {
                if !opBuf.canLazyFormat {
                    var condText = ""
                    cqSerializeCondition(item.condition, into: &condText)
                    output.appendPlainString(condText)
                }
                if (flags & 0x10) != 0 {
                    var propSet: Set<Swift.String>?
                    var hasGeneralEnclosed = false
                    cqCollectConditionQueries(item.condition, customPropertyNames: &propSet, hasGeneralEnclosed: &hasGeneralEnclosed)
                    if let propSet {
                        compiledHint = cqStoreStylePropNamesHint(Array(propSet))
                    }
                }
                opBuf.emit(to: &output)
            } else {
                var condText = ""
                cqSerializeCondition(item.condition, into: &condText)
                output.appendPlainString(condText)
                var propSet: Set<Swift.String>?
                var hasGeneralEnclosed = false
                cqCollectConditionQueries(
                    item.condition,
                    customPropertyNames: &propSet,
                    hasGeneralEnclosed: &hasGeneralEnclosed
                )
                if !hasGeneralEnclosed {
                    let entry = CompiledCQEntry(
                        condition: item.condition,
                        customPropertyNames: propSet.map(Array.init) ?? [],
                        text: condText,
                        envMask: mask
                    )
                    compiledHint = storeCompiledCQCondition(parserFlags: parserFlags, entry: entry)
                }
            }
        }
        let nameAtom = item.name.isEmpty ? emptyAtom : makeUnicodeAtomString(item.name)
        let packedMeta = UInt64(flags) | (UInt64(mask) << 8) | (UInt64(compiledHint) << 32)
        _ = output.queryStep(packedMeta, totalCount, nameAtom)
    }
}

func cqCustomPropertyNamesForCondition(
    _ compiledHint: UInt32,
    _ rawCondition: borrowing WTF.String
) -> [Swift.String] {
    if compiledHint != 0 {
        let tag = compiledHint & 0xC000_0000
        if tag == 0x8000_0000, let inlineProps = cqDecodeInlineCustomPropHint(compiledHint) {
            return inlineProps
        }
        if tag == 0xC000_0000 {
            let idx = Int(compiledHint & 0x3FFF_FFFF)
            let found: [Swift.String]? = compiledCQStylePropsRegistry.withLock { list in
                idx < list.count ? list[idx] : nil
            }
            if let found {
                return found
            }
        }
        if let hit = lookupCompiledCQByHint(compiledHint, parserFlags: 0xFF) {
            return hit.customPropertyNames
        }
    }
    return cqCustomPropertyNamesForCondition(rawCondition)
}

@inline(always)
private func cqRawWTFStringMayContainCustomProp(_ raw: borrowing WTF.String) -> Bool {
    if raw.isEmpty() { return false }
    if raw.is8Bit() {
        let characters: Span<WTF.Latin1Character> = raw.span8()
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(characters)
        var prevDash = false
        for i in bytes.indices {
            let b = bytes[i]
            if b == 0x5C { return true }
            if b == 0x2D {
                if prevDash { return true }
                prevDash = true
            } else {
                prevDash = false
            }
        }
        return false
    }
    let units: Span<UInt16> = raw.checkedSpan16()
    var prevDash = false
    for i in units.indices {
        let u = units[i]
        if u == 0x5C { return true }
        if u == 0x2D {
            if prevDash { return true }
            prevDash = true
        } else {
            prevDash = false
        }
    }
    return false
}

func cqCustomPropertyNamesForCondition(_ rawCondition: borrowing WTF.String) -> [Swift.String] {
    guard cqRawWTFStringMayContainCustomProp(rawCondition) else {
        return []
    }
    let condText = cqSwiftString(from: rawCondition)
    var flags: UInt8 = 0
    while flags <= 3 {
        if let hit = lookupCompiledCQCondition(condText, parserFlags: flags) {
            return hit.customPropertyNames
        }
        flags &+= 1
    }
    var cursor = CQTokenCursor(source: condText)
    guard
        let parsed = cqConsumeCondition(
            &cursor,
            inFunction: nil,
            scrollStateEnabled: true,
            treeCountingEnabled: true,
            requireEndOfInput: true
        ),
        cursor.atEnd
    else {
        return []
    }
    var propSet: Set<Swift.String>?
    var hasGeneralEnclosed = false
    cqCollectConditionQueries(
        parsed,
        customPropertyNames: &propSet,
        hasGeneralEnclosed: &hasGeneralEnclosed
    )
    return propSet.map(Array.init) ?? []
}

@inline(always)
private func cqInsertCustomProp(_ name: Swift.String, into names: inout Set<Swift.String>?) {
    if names == nil {
        names = Set(minimumCapacity: 4)
    }
    names?.insert(name)
}

private func cqCollectReferencedCustomProperties(in tokens: [CQToken], into names: inout Set<Swift.String>?) {
    var i = 0
    while i < tokens.count {
        let tok = tokens[i]
        switch tok {
        case .ident(let s):
            if cqIsCustomPropertyName(s) {
                cqInsertCustomProp(s, into: &names)
            }
        case .function(let fn) where cqEqualLettersIgnoringASCIICase(fn, "var"):
            var j = i + 1
            while j < tokens.count, tokens[j].isWhitespace {
                j += 1
            }
            if j < tokens.count, case .ident(let prop) = tokens[j], cqIsCustomPropertyName(prop) {
                cqInsertCustomProp(prop, into: &names)
            }
        default:
            break
        }
        i += 1
    }
}

private func cqCollectValueCustomProperties(_ value: CQValue?, into names: inout Set<Swift.String>?) {
    guard let value else { return }
    if case .customProperty(let cp) = value {
        if cqIsCustomPropertyName(cp.propertyName) {
            cqInsertCustomProp(cp.propertyName, into: &names)
        }
        cqCollectReferencedCustomProperties(in: cp.tokens, into: &names)
    }
}

private func cqCollectConditionQueries(
    _ condition: CQCondition,
    customPropertyNames: inout Set<Swift.String>?,
    hasGeneralEnclosed: inout Bool
) {
    for q in condition.queries {
        switch q {
        case .condition(let sub):
            cqCollectConditionQueries(
                sub,
                customPropertyNames: &customPropertyNames,
                hasGeneralEnclosed: &hasGeneralEnclosed
            )
        case .feature(let f):
            if cqIsCustomPropertyName(f.name) {
                cqInsertCustomProp(f.name, into: &customPropertyNames)
            }
            cqCollectValueCustomProperties(f.leftComparison?.value, into: &customPropertyNames)
            cqCollectValueCustomProperties(f.rightComparison?.value, into: &customPropertyNames)
            cqCollectValueCustomProperties(f.subject, into: &customPropertyNames)
        case .generalEnclosed:
            hasGeneralEnclosed = true
        }
    }
}

private func cqLoadCustomProperty(
    _ propName: Swift.String,
    into context: inout CQFeatureEvaluationContext,
    evaluator: inout WebCore.Style.QueryEvaluationFacade,
    isIfQuery: Bool,
    tainted: inout Bool
) {
    if let cached = context.customProperties[propName] {
        if cached.isAttrTainted {
            tainted = true
        }
        return
    }
    let status = evaluator.lookupCustomPropertyOrSubquery(isIfQuery ? 2 : 0, makeUnicodeAtomString(propName), WTF.AtomString())
    let propTainted = (status & 2) != 0
    if propTainted {
        tainted = true
    }
    if (status & 1) == 0 {
        context.customProperties[propName] = CQCustomPropertyEntry(
            tokens: [],
            isGuaranteedInvalid: true,
            isAttrTainted: propTainted
        )
        return
    }
    let rawVal = cqSwiftString(from: evaluator.stringAt(2))
    context.customProperties[propName] = CQCustomPropertyEntry(
        tokens: cqTokenize(rawVal),
        isGuaranteedInvalid: false,
        isAttrTainted: propTainted
    )
}

private func cqPopulateMetrics(
    neededMask: UInt16,
    into metrics: inout CQConversionMetrics,
    loadedMask: inout UInt16,
    evaluator: inout WebCore.Style.QueryEvaluationFacade
) {
    let missing = neededMask & ~loadedMask
    if missing == 0 {
        return
    }
    loadedMask |= missing
    if (missing & cqFlagNeedsRootFont) != 0 {
        let rootFont = evaluator.metricAt(2)
        metrics.rootFontSizePx = rootFont > 0.0 ? rootFont : 16.0
        if (loadedMask & cqFlagNeedsElemFont) == 0 {
            metrics.fontSizePx = metrics.rootFontSizePx
        }
    }
    if (missing & cqFlagNeedsElemFont) != 0 {
        let fontPx = evaluator.metricAt(9)
        if fontPx > 0.0 {
            metrics.fontSizePx = fontPx
        } else {
            if (loadedMask & cqFlagNeedsRootFont) == 0 {
                let rootFont = evaluator.metricAt(2)
                metrics.rootFontSizePx = rootFont > 0.0 ? rootFont : 16.0
                loadedMask |= cqFlagNeedsRootFont
            }
            metrics.fontSizePx = metrics.rootFontSizePx
        }
    }
    if (missing & cqFlagNeedsRootOrViewport) != 0 {
        metrics.viewportWidthPx = evaluator.metricAt(0)
        metrics.viewportHeightPx = evaluator.metricAt(1)
    }
    if (missing & cqFlagNeedsFontMetrics) != 0 {
        metrics.xHeightPx = evaluator.metricAt(10)
        metrics.capHeightPx = evaluator.metricAt(11)
        metrics.zeroWidthPx = evaluator.metricAt(12)
        metrics.ideogramWidthPx = evaluator.metricAt(13)
        metrics.lineHeightPx = evaluator.metricAt(14)
        metrics.rootXHeightPx = evaluator.metricAt(15)
        metrics.rootCapHeightPx = evaluator.metricAt(16)
        metrics.rootZeroWidthPx = evaluator.metricAt(17)
        metrics.rootIdeogramWidthPx = evaluator.metricAt(18)
        metrics.rootLineHeightPx = evaluator.metricAt(19)
    }
    if (missing & cqFlagNeedsViewportVariants) != 0 {
        metrics.smallViewportWidthPx = evaluator.metricAt(20)
        metrics.smallViewportHeightPx = evaluator.metricAt(21)
        metrics.largeViewportWidthPx = evaluator.metricAt(22)
        metrics.largeViewportHeightPx = evaluator.metricAt(23)
        metrics.dynamicViewportWidthPx = evaluator.metricAt(24)
        metrics.dynamicViewportHeightPx = evaluator.metricAt(25)
    }
    if (missing & cqFlagNeedsContainerUnits) != 0 {
        metrics.cqw100Px = evaluator.metricAt(27)
        metrics.cqh100Px = evaluator.metricAt(28)
        metrics.cqi100Px = evaluator.metricAt(29)
        metrics.cqb100Px = evaluator.metricAt(30)
    }
    if (missing & cqFlagNeedsTreeCounting) != 0 {
        metrics.siblingIndex = Int(evaluator.metricAt(31))
        metrics.siblingCount = Int(evaluator.metricAt(32))
    }
}

private func cqEvaluateStyleRangeTokensWithFacade(
    _ tokens: [CQToken],
    context: inout CQFeatureEvaluationContext,
    evaluator: inout WebCore.Style.QueryEvaluationFacade
) -> CQStyleRangeValue? {
    var tokMask: UInt16 = 0
    classifyCQTokensEnv(tokens, into: &tokMask)
    cqPopulateMetrics(
        neededMask: tokMask,
        into: &context.metrics,
        loadedMask: &context.loadedMetricsMask,
        evaluator: &evaluator
    )
    return cqEvaluateStyleRangeTokens(tokens, metrics: context.metrics)
}

private func cqResolveStyleRangeOperandWithFacade(
    operandValue: CQValue?,
    barePropertyName: Swift.String,
    context: inout CQFeatureEvaluationContext,
    evaluator: inout WebCore.Style.QueryEvaluationFacade,
    isIfQuery: Bool,
    tainted: inout Bool
) -> (value: CQStyleRangeValue?, invalidSyntax: Bool) {
    if !barePropertyName.isEmpty {
        cqLoadCustomProperty(
            barePropertyName,
            into: &context,
            evaluator: &evaluator,
            isIfQuery: isIfQuery,
            tainted: &tainted
        )
        guard let entry = context.customProperties[barePropertyName], !entry.isGuaranteedInvalid else {
            return (nil, false)
        }
        return (
            cqEvaluateStyleRangeTokensWithFacade(entry.tokens, context: &context, evaluator: &evaluator),
            false
        )
    }
    guard case .customProperty(let decl) = operandValue else {
        return (nil, false)
    }
    if let bare = cqBareCustomPropertyName(decl.tokens[...]) {
        cqLoadCustomProperty(
            bare,
            into: &context,
            evaluator: &evaluator,
            isIfQuery: isIfQuery,
            tainted: &tainted
        )
        guard let entry = context.customProperties[bare], !entry.isGuaranteedInvalid else {
            return (nil, false)
        }
        return (
            cqEvaluateStyleRangeTokensWithFacade(entry.tokens, context: &context, evaluator: &evaluator),
            false
        )
    }
    if !decl.hasSubstitutionFunction && decl.cssWideKeyword == nil {
        return (
            cqEvaluateStyleRangeTokensWithFacade(decl.tokens, context: &context, evaluator: &evaluator),
            false
        )
    }
    if isIfQuery && decl.hasSubstitutionFunction {
        var refs: Set<Swift.String>?
        cqCollectReferencedCustomProperties(in: decl.tokens, into: &refs)
        if let refs {
            for refName in refs {
                _ = evaluator.lookupCustomPropertyOrSubquery(2, makeUnicodeAtomString(refName), WTF.AtomString())
            }
        }
    }
    let status = evaluator.lookupCustomPropertyOrSubquery(6, WTF.AtomString(), makeUnicodeAtomString(decl.cssText))
    if (status & 2) != 0 {
        tainted = true
    }
    if (status & 4) != 0 {
        return (nil, true)
    }
    guard (status & 1) != 0 else {
        return (nil, false)
    }
    let resolvedTokens = cqTokenize(cqSwiftString(from: evaluator.stringAt(2)))
    return (
        cqEvaluateStyleRangeTokensWithFacade(resolvedTokens, context: &context, evaluator: &evaluator),
        false
    )
}

private func cqEvaluateStyleFeatureWithFacade(
    _ feature: CQFeature,
    context: inout CQFeatureEvaluationContext,
    evaluator: inout WebCore.Style.QueryEvaluationFacade,
    isIfQuery: Bool,
    tainted: inout Bool
) -> CQEvaluationResult {
    if feature.syntax == .range {
        if isIfQuery && !feature.name.isEmpty {
            cqLoadCustomProperty(
                feature.name,
                into: &context,
                evaluator: &evaluator,
                isIfQuery: true,
                tainted: &tainted
            )
        }
        guard context.hasParentStyle else {
            return .falseResult
        }
        let centerOutcome = cqResolveStyleRangeOperandWithFacade(
            operandValue: feature.subject,
            barePropertyName: feature.name,
            context: &context,
            evaluator: &evaluator,
            isIfQuery: isIfQuery,
            tainted: &tainted
        )
        if centerOutcome.invalidSyntax {
            return .unknown
        }
        var leftVal: CQStyleRangeValue?
        if let left = feature.leftComparison {
            let leftOutcome = cqResolveStyleRangeOperandWithFacade(
                operandValue: left.value,
                barePropertyName: "",
                context: &context,
                evaluator: &evaluator,
                isIfQuery: isIfQuery,
                tainted: &tainted
            )
            if leftOutcome.invalidSyntax {
                return .unknown
            }
            leftVal = leftOutcome.value
        }
        var rightVal: CQStyleRangeValue?
        if let right = feature.rightComparison {
            let rightOutcome = cqResolveStyleRangeOperandWithFacade(
                operandValue: right.value,
                barePropertyName: "",
                context: &context,
                evaluator: &evaluator,
                isIfQuery: isIfQuery,
                tainted: &tainted
            )
            if rightOutcome.invalidSyntax {
                return .unknown
            }
            rightVal = rightOutcome.value
        }
        guard let center = centerOutcome.value else {
            return .falseResult
        }
        if feature.leftComparison != nil && leftVal == nil {
            return .falseResult
        }
        if feature.rightComparison != nil && rightVal == nil {
            return .falseResult
        }
        guard cqStyleRangeValuesShareCategory([center, leftVal, rightVal]) else {
            return .falseResult
        }
        if let left = feature.leftComparison, let lv = leftVal,
            !cqCompare(left.op, lv.canonicalValue, center.canonicalValue)
        {
            return .falseResult
        }
        if let right = feature.rightComparison, let rv = rightVal,
            !cqCompare(right.op, center.canonicalValue, rv.canonicalValue)
        {
            return .falseResult
        }
        return .trueResult
    }

    guard let right = feature.rightComparison else {
        cqLoadCustomProperty(
            feature.name,
            into: &context,
            evaluator: &evaluator,
            isIfQuery: isIfQuery,
            tainted: &tainted
        )
        guard context.hasParentStyle else {
            return .falseResult
        }
        if let currentEntry = context.customProperties[feature.name], !currentEntry.isGuaranteedInvalid {
            return .trueResult
        }
        return .falseResult
    }

    guard case .customProperty(let decl) = right.value else {
        return .falseResult
    }
    if isIfQuery && decl.hasSubstitutionFunction {
        var refs: Set<Swift.String>?
        cqCollectReferencedCustomProperties(in: decl.tokens, into: &refs)
        if let refs {
            for refName in refs where refName != feature.name {
                _ = evaluator.lookupCustomPropertyOrSubquery(2, makeUnicodeAtomString(refName), WTF.AtomString())
            }
        }
    }
    let status: UInt8
    var nameUtf8 = feature.name.utf8Span
    var exprUtf8 = decl.cssText.utf8Span
    if !isIfQuery && nameUtf8.checkForASCII() && exprUtf8.checkForASCII() {
        let nameSpan = nameUtf8.span
        let exprSpan = exprUtf8.span
        var lo = 0
        var hi = exprSpan.count
        while lo < hi && (exprSpan[lo] == 0x20 || exprSpan[lo] == 0x09 || exprSpan[lo] == 0x0A || exprSpan[lo] == 0x0D || exprSpan[lo] == 0x0C) {
            lo &+= 1
        }
        while hi > lo && (exprSpan[hi &- 1] == 0x20 || exprSpan[hi &- 1] == 0x09 || exprSpan[hi &- 1] == 0x0A || exprSpan[hi &- 1] == 0x0D || exprSpan[hi &- 1] == 0x0C) {
            hi &-= 1
        }
        let trimmed = exprSpan.extracting(lo..<hi)
        let isSimpleIdent = cqIsSimpleNonCSSWideIdent(trimmed)
        status = evaluator.lookupCustomPropertyBytes(
            isSimpleIdent ? 7 : 5,
            nameSpan,
            isSimpleIdent ? trimmed : exprSpan
        )
    } else {
        status = evaluator.lookupCustomPropertyOrSubquery(
            5,
            makeUnicodeAtomString(feature.name),
            makeUnicodeAtomString(decl.cssText)
        )
    }
    if (status & 2) != 0 {
        tainted = true
    }
    if (status & 4) != 0 {
        return .unknown
    }
    guard context.hasParentStyle else {
        return .falseResult
    }
    return (status & 1) != 0 ? .trueResult : .falseResult
}

private func cqEvaluateConditionWithFacade(
    _ condition: CQCondition,
    context: inout CQFeatureEvaluationContext,
    evaluator: inout WebCore.Style.QueryEvaluationFacade,
    isIfQuery: Bool,
    tainted: inout Bool
) -> CQEvaluationResult {
    if condition.queries.isEmpty {
        return .unknown
    }
    switch condition.logicalOperator {
    case .notOp:
        return cqNegate(
            cqEvaluateParensWithFacade(
                condition.queries[0],
                context: &context,
                evaluator: &evaluator,
                isIfQuery: isIfQuery,
                tainted: &tainted
            )
        )
    case .andOp:
        var acc: CQEvaluationResult = .trueResult
        for item in condition.queries {
            let res = cqEvaluateParensWithFacade(
                item,
                context: &context,
                evaluator: &evaluator,
                isIfQuery: isIfQuery,
                tainted: &tainted
            )
            if res == .falseResult {
                return .falseResult
            }
            if res == .unknown {
                acc = .unknown
            }
        }
        return acc
    case .orOp:
        var acc: CQEvaluationResult = .falseResult
        for item in condition.queries {
            let res = cqEvaluateParensWithFacade(
                item,
                context: &context,
                evaluator: &evaluator,
                isIfQuery: isIfQuery,
                tainted: &tainted
            )
            if res == .trueResult {
                return .trueResult
            }
            if res == .unknown {
                acc = .unknown
            }
        }
        return acc
    }
}

private func cqEvaluateParensWithFacade(
    _ item: CQQueryInParens,
    context: inout CQFeatureEvaluationContext,
    evaluator: inout WebCore.Style.QueryEvaluationFacade,
    isIfQuery: Bool,
    tainted: inout Bool
) -> CQEvaluationResult {
    switch item {
    case .condition(let sub):
        return cqEvaluateConditionWithFacade(
            sub,
            context: &context,
            evaluator: &evaluator,
            isIfQuery: isIfQuery,
            tainted: &tainted
        )
    case .feature(let feat):
        if isIfQuery {
            guard feat.schemaKind == .style else {
                return .unknown
            }
            return cqEvaluateStyleFeatureWithFacade(
                feat,
                context: &context,
                evaluator: &evaluator,
                isIfQuery: true,
                tainted: &tainted
            )
        }
        if feat.schemaKind == .style {
            return cqEvaluateStyleFeatureWithFacade(
                feat,
                context: &context,
                evaluator: &evaluator,
                isIfQuery: false,
                tainted: &tainted
            )
        }
        return cqEvaluateFeature(feat, context: context)
    case .generalEnclosed(let enclosed):
        guard isIfQuery else {
            return .unknown
        }
        if cqEqualLettersIgnoringASCIICase(enclosed.name, "media") {
            return evaluateIfMediaSubquery(
                enclosed.text,
                contextFlags: context.mqContextFlags,
                evaluator: &evaluator
            )
        }
        if cqEqualLettersIgnoringASCIICase(enclosed.name, "supports") {
            let r = evaluator.lookupCustomPropertyOrSubquery(
                4,
                WTF.AtomString(),
                makeUnicodeAtomString(enclosed.text)
            )
            return (r == 1) ? .trueResult : ((r == 0) ? .falseResult : .unknown)
        }
        return .unknown
    }
}

@inline(always)
private func evaluateCQCompiledLeaf(
    _ op: WebCore.MQ.CompiledQueryOp,
    sizeEligible: Bool,
    isHoriz: Bool,
    physicalWidth: CQLayoutUnit,
    physicalHeight: CQLayoutUnit,
    unzoomedWidth: CQLayoutUnit,
    unzoomedHeight: CQLayoutUnit,
    rootFontPx: Double,
    elemFontPx: Double,
    vw: Double,
    vh: Double,
    cqw100: Double,
    cqh100: Double,
    cqi100: Double,
    cqb100: Double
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
    case CompiledQueryOpcode.width, CompiledQueryOpcode.height,
        CompiledQueryOpcode.inlineSize, CompiledQueryOpcode.blockSize:
        guard sizeEligible else { return 2 }
        let actual: CQLayoutUnit
        switch op.opcode {
        case CompiledQueryOpcode.width:
            actual = unzoomedWidth
        case CompiledQueryOpcode.height:
            actual = unzoomedHeight
        case CompiledQueryOpcode.inlineSize:
            actual = isHoriz ? unzoomedWidth : unzoomedHeight
        default:
            actual = isHoriz ? unzoomedHeight : unzoomedWidth
        }
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return actual.rawValue != 0 ? 1 : 0
        }
        if unit == CompiledQueryOpcode.unitPx {
            guard !op.value.isNaN else { return 2 }
            return compiledQueryCompare(cmp, actual.rawValue, CQLayoutUnit(px: op.value).rawValue)
        }
        let px: Double
        switch unit {
        case CompiledQueryOpcode.unitEm: px = op.value * elemFontPx
        case CompiledQueryOpcode.unitRem: px = op.value * rootFontPx
        case CompiledQueryOpcode.unitVw: px = op.value * (vw / 100.0)
        case CompiledQueryOpcode.unitVh: px = op.value * (vh / 100.0)
        case CompiledQueryOpcode.unitVmin: px = op.value * (min(vw, vh) / 100.0)
        case CompiledQueryOpcode.unitVmax: px = op.value * (max(vw, vh) / 100.0)
        case CompiledQueryOpcode.unitCqw: px = op.value * (cqw100 / 100.0)
        case CompiledQueryOpcode.unitCqh: px = op.value * (cqh100 / 100.0)
        case CompiledQueryOpcode.unitCqi: px = op.value * (cqi100 / 100.0)
        case CompiledQueryOpcode.unitCqb: px = op.value * (cqb100 / 100.0)
        case CompiledQueryOpcode.unitCqmin: px = op.value * (min(cqi100, cqb100) / 100.0)
        case CompiledQueryOpcode.unitCqmax: px = op.value * (max(cqi100, cqb100) / 100.0)
        default: return 2
        }
        guard !px.isNaN else { return 2 }
        return compiledQueryCompare(cmp, actual.rawValue, CQLayoutUnit(px: px).rawValue)
    case CompiledQueryOpcode.orientation:
        guard sizeEligible else { return 2 }
        let id =
            (physicalHeight.rawValue >= physicalWidth.rawValue)
            ? WebCore.CSSValueID.Portrait.rawValue
            : WebCore.CSSValueID.Landscape.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)
    case CompiledQueryOpcode.aspectRatio:
        guard sizeEligible else { return 2 }
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return physicalWidth.rawValue != 0 ? 1 : 0
        }
        let den = Double(op.reserved)
        let lhs = den != 0.0 ? (physicalWidth.doublePx * den) : 0.0
        let rhs = den != 0.0 ? (physicalHeight.doublePx * op.value) : 1.0
        return compiledQueryCompare(cmp, lhs, rhs)
    default:
        return 2
    }
}

@inline(never)
private func evaluateCQCompiledStyleLeaf(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    mainOp: WebCore.MQ.CompiledQueryOp,
    contOp: WebCore.MQ.CompiledQueryOp?,
    statePacked: UInt64
) -> UInt8 {
    var pBuf = InlineArray<20, UInt8>(repeating: 0)
    var vBuf = InlineArray<20, UInt8>(repeating: 0)
    guard let lengths = unpackCompiledStyleBytes(mainOp: mainOp, contOp: contOp, propOut: &pBuf, valOut: &vBuf) else {
        return 2
    }
    if (statePacked & (1 << 4)) == 0 {
        return 0
    }
    let propSpan = pBuf.span.extracting(0..<lengths.propLen)
    if (mainOp.cmpAndUnit & 1) != 0 {
        let status = evaluator.lookupCustomPropertyBytes(0, propSpan, Span())
        return (status & 1) != 0 ? 1 : 0
    }
    var lo = 0
    var hi = lengths.valLen
    while lo < hi {
        let b = vBuf[lo]
        if b != 0x20 && b != 0x09 && b != 0x0A && b != 0x0D && b != 0x0C { break }
        lo &+= 1
    }
    while hi > lo {
        let b = vBuf[hi &- 1]
        if b != 0x20 && b != 0x09 && b != 0x0A && b != 0x0D && b != 0x0C { break }
        hi &-= 1
    }
    let valSpan = vBuf.span.extracting(0..<lengths.valLen)
    let trimmed = vBuf.span.extracting(lo..<hi)
    let isSimpleIdent = cqIsSimpleNonCSSWideIdent(trimmed)
    let status = isSimpleIdent
        ? evaluator.lookupCustomPropertyBytes(7, propSpan, trimmed)
        : evaluator.lookupCustomPropertyBytes(5, propSpan, valSpan)
    return (status & 4) != 0 ? 2 : ((status & 1) != 0 ? 1 : 0)
}

@inline(always)
private func evaluateCQCompiledSizeLeaf(
    _ op: WebCore.MQ.CompiledQueryOp,
    sizeEligible: Bool,
    isHoriz: Bool,
    physicalWidth: CQLayoutUnit,
    physicalHeight: CQLayoutUnit,
    unzoomedWidth: CQLayoutUnit,
    unzoomedHeight: CQLayoutUnit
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
    case CompiledQueryOpcode.width, CompiledQueryOpcode.height,
        CompiledQueryOpcode.inlineSize, CompiledQueryOpcode.blockSize:
        guard sizeEligible else { return 2 }
        let actual: CQLayoutUnit
        switch op.opcode {
        case CompiledQueryOpcode.width:
            actual = unzoomedWidth
        case CompiledQueryOpcode.height:
            actual = unzoomedHeight
        case CompiledQueryOpcode.inlineSize:
            actual = isHoriz ? unzoomedWidth : unzoomedHeight
        default:
            actual = isHoriz ? unzoomedHeight : unzoomedWidth
        }
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return actual.rawValue != 0 ? 1 : 0
        }
        guard unit == CompiledQueryOpcode.unitPx, !op.value.isNaN else { return 2 }
        return compiledQueryCompare(cmp, actual.rawValue, CQLayoutUnit(px: op.value).rawValue)
    case CompiledQueryOpcode.orientation:
        guard sizeEligible else { return 2 }
        let id =
            (physicalHeight.rawValue >= physicalWidth.rawValue)
            ? WebCore.CSSValueID.Portrait.rawValue
            : WebCore.CSSValueID.Landscape.rawValue
        return compiledQueryEvalIdent(cmp, op.aux, id)
    case CompiledQueryOpcode.aspectRatio:
        guard sizeEligible else { return 2 }
        if cmp == CompiledQueryOpcode.cmpBoolean {
            return physicalWidth.rawValue != 0 ? 1 : 0
        }
        let den = Double(op.reserved)
        let lhs = den != 0.0 ? (physicalWidth.doublePx * den) : 0.0
        let rhs = den != 0.0 ? (physicalHeight.doublePx * op.value) : 1.0
        return compiledQueryCompare(cmp, lhs, rhs)
    default:
        return 2
    }
}

func evaluateCompiledCQSizeFast(
    _ compiledOps: Span<WebCore.MQ.CompiledQueryOp>,
    statePacked: UInt64,
    widthTicks: Int32,
    heightTicks: Int32,
    usedZoom: Double
) -> UInt8 {
    if statePacked == 0 {
        return 0
    }
    let sizeEligible = (statePacked & 0x07) == 0x07
    let isHoriz = ((statePacked >> 7) & 1) != 0
    let physicalWidth = CQLayoutUnit(rawValue: widthTicks > 0 ? widthTicks : 0)
    let physicalHeight = CQLayoutUnit(rawValue: heightTicks > 0 ? heightTicks : 0)
    let needUnzoom = (statePacked & (1 << 21)) != 0 && usedZoom != 1.0 && usedZoom > 0.0
    let unzoomedWidth = needUnzoom ? physicalWidth.unapplyingZoom(usedZoom) : physicalWidth
    let unzoomedHeight = needUnzoom ? physicalHeight.unapplyingZoom(usedZoom) : physicalHeight
    let count = compiledOps.count
    if count == 1 {
        return evaluateCQCompiledSizeLeaf(
            compiledOps[0],
            sizeEligible: sizeEligible,
            isHoriz: isHoriz,
            physicalWidth: physicalWidth,
            physicalHeight: physicalHeight,
            unzoomedWidth: unzoomedWidth,
            unzoomedHeight: unzoomedHeight
        )
    }
    var stack: InlineArray<16, UInt8> = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    var sp = 0
    var idx = 0
    while idx < count {
        let op = compiledOps[idx]
        switch op.opcode {
        case CompiledQueryOpcode.not:
            guard sp >= 1 else { return 2 }
            stack[sp - 1] = compiledQueryKleeneNot(stack[sp - 1])
        case CompiledQueryOpcode.and:
            guard sp >= 2 else { return 2 }
            stack[sp - 2] = compiledQueryKleeneAnd(stack[sp - 2], stack[sp - 1])
            sp -= 1
        case CompiledQueryOpcode.or:
            guard sp >= 2 else { return 2 }
            stack[sp - 2] = compiledQueryKleeneOr(stack[sp - 2], stack[sp - 1])
            sp -= 1
        case CompiledQueryOpcode.rangeAnd:
            guard sp >= 2 else { return 2 }
            stack[sp - 2] = compiledQueryKleeneRangeAnd(stack[sp - 2], stack[sp - 1])
            sp -= 1
        default:
            guard sp < 16 else { return 2 }
            stack[sp] = evaluateCQCompiledSizeLeaf(
                op,
                sizeEligible: sizeEligible,
                isHoriz: isHoriz,
                physicalWidth: physicalWidth,
                physicalHeight: physicalHeight,
                unzoomedWidth: unzoomedWidth,
                unzoomedHeight: unzoomedHeight
            )
            sp += 1
        }
        idx &+= 1
    }
    return sp == 1 ? stack[0] : 2
}

private struct CQExtraUnitMetrics {
    var rootFontPx: Double = 16.0
    var elemFontPx: Double = 16.0
    var vw: Double = 0.0
    var vh: Double = 0.0
    var cqw100: Double = 0.0
    var cqh100: Double = 0.0
    var cqi100: Double = 0.0
    var cqb100: Double = 0.0
}

@inline(never)
private func loadCQExtraUnitMetrics(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    envMask: UInt16
) -> CQExtraUnitMetrics {
    var m = CQExtraUnitMetrics()
    if (envMask & cqFlagNeedsRootFont) != 0 {
        let rf = evaluator.metricAt(2)
        m.rootFontPx = rf > 0.0 ? rf : 16.0
        m.elemFontPx = m.rootFontPx
    }
    if (envMask & cqFlagNeedsElemFont) != 0 {
        let ef = evaluator.metricAt(9)
        if ef > 0.0 {
            m.elemFontPx = ef
        } else {
            if (envMask & cqFlagNeedsRootFont) == 0 {
                let rf = evaluator.metricAt(2)
                m.rootFontPx = rf > 0.0 ? rf : 16.0
            }
            m.elemFontPx = m.rootFontPx
        }
    }
    if (envMask & cqFlagNeedsRootOrViewport) != 0 {
        m.vw = evaluator.metricAt(0)
        m.vh = evaluator.metricAt(1)
    }
    if (envMask & cqFlagNeedsContainerUnits) != 0 {
        m.cqw100 = evaluator.metricAt(27)
        m.cqh100 = evaluator.metricAt(28)
        m.cqi100 = evaluator.metricAt(29)
        m.cqb100 = evaluator.metricAt(30)
    }
    return m
}

@inline(never)
private func evaluateCQCompiledFastPath(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    compiledOps: Span<WebCore.MQ.CompiledQueryOp>,
    envMask: UInt16,
    reqFlags: UInt8,
    statePacked: UInt64,
    precomputedWidthPx: Double,
    precomputedHeightPx: Double,
    precomputedUsedZoom: Double
) -> UInt16 {
    if statePacked == 0 {
        return 0
    }
    let sizeEligible = (statePacked & 0x07) == 0x07
    let hasPrecomputedSize = (statePacked & (1 << 22)) != 0
    let needSizeMetrics = sizeEligible && (reqFlags & 0x0F) != 0
    let isHoriz = ((statePacked >> 7) & 1) != 0

    var usedZoom: Double = 1.0
    if needSizeMetrics
        && ((statePacked & (1 << 21)) != 0
            || (envMask & (cqFlagNeedsZoom | cqFlagNeedsElemFont | cqFlagNeedsRootFont)) != 0)
    {
        let z = hasPrecomputedSize ? precomputedUsedZoom : evaluator.metricAt(8)
        if z > 0.0 {
            usedZoom = z
        }
    }

    let needWidth =
        needSizeMetrics
        && ((envMask & cqFlagNeedsWidth) != 0
            || (isHoriz ? (envMask & cqFlagNeedsInlineSize) != 0 : (envMask & cqFlagNeedsBlockSize) != 0))
    let needHeight =
        needSizeMetrics
        && ((envMask & cqFlagNeedsHeight) != 0
            || (isHoriz ? (envMask & cqFlagNeedsBlockSize) != 0 : (envMask & cqFlagNeedsInlineSize) != 0))

    var physicalWidth = CQLayoutUnit(rawValue: 0)
    var unzoomedWidth = CQLayoutUnit(rawValue: 0)
    if needWidth {
        let wPx = hasPrecomputedSize ? precomputedWidthPx : evaluator.metricAt(3)
        physicalWidth = CQLayoutUnit(px: wPx >= 0.0 ? wPx : 0.0)
        unzoomedWidth = usedZoom != 1.0 ? physicalWidth.unapplyingZoom(usedZoom) : physicalWidth
    }

    var physicalHeight = CQLayoutUnit(rawValue: 0)
    var unzoomedHeight = CQLayoutUnit(rawValue: 0)
    if needHeight {
        let hPx = hasPrecomputedSize ? precomputedHeightPx : evaluator.metricAt(4)
        physicalHeight = CQLayoutUnit(px: hPx >= 0.0 ? hPx : 0.0)
        unzoomedHeight = usedZoom != 1.0 ? physicalHeight.unapplyingZoom(usedZoom) : physicalHeight
    }

    let cqExtraUnitsMask: UInt16 =
        cqFlagNeedsRootFont | cqFlagNeedsElemFont | cqFlagNeedsRootOrViewport | cqFlagNeedsContainerUnits
    let extra = (sizeEligible && (envMask & cqExtraUnitsMask) != 0)
        ? loadCQExtraUnitMetrics(&evaluator, envMask: envMask)
        : CQExtraUnitMetrics()

    var stack: InlineArray<16, UInt8> = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
    var sp = 0
    var pendingStyleCont: WebCore.MQ.CompiledQueryOp?
    var idx = 0
    let count = compiledOps.count
    while idx < count {
        let op = compiledOps[idx]
        switch op.opcode {
        case CompiledQueryOpcode.styleDataContinuation:
            pendingStyleCont = op
        case CompiledQueryOpcode.styleCustomProperty:
            guard sp < 16 else { return 2 }
            let styleRes = evaluateCQCompiledStyleLeaf(
                &evaluator,
                mainOp: op,
                contOp: pendingStyleCont,
                statePacked: statePacked
            )
            pendingStyleCont = nil
            stack[sp] = styleRes
            sp += 1
        case CompiledQueryOpcode.not:
            guard sp >= 1 else { return 2 }
            stack[sp - 1] = compiledQueryKleeneNot(stack[sp - 1])
        case CompiledQueryOpcode.and:
            guard sp >= 2 else { return 2 }
            stack[sp - 2] = compiledQueryKleeneAnd(stack[sp - 2], stack[sp - 1])
            sp -= 1
        case CompiledQueryOpcode.or:
            guard sp >= 2 else { return 2 }
            stack[sp - 2] = compiledQueryKleeneOr(stack[sp - 2], stack[sp - 1])
            sp -= 1
        case CompiledQueryOpcode.rangeAnd:
            guard sp >= 2 else { return 2 }
            stack[sp - 2] = compiledQueryKleeneRangeAnd(stack[sp - 2], stack[sp - 1])
            sp -= 1
        default:
            guard sp < 16 else { return 2 }
            stack[sp] = evaluateCQCompiledLeaf(
                op,
                sizeEligible: sizeEligible,
                isHoriz: isHoriz,
                physicalWidth: physicalWidth,
                physicalHeight: physicalHeight,
                unzoomedWidth: unzoomedWidth,
                unzoomedHeight: unzoomedHeight,
                rootFontPx: extra.rootFontPx,
                elemFontPx: extra.elemFontPx,
                vw: extra.vw,
                vh: extra.vh,
                cqw100: extra.cqw100,
                cqh100: extra.cqh100,
                cqi100: extra.cqi100,
                cqb100: extra.cqb100
            )
            sp += 1
        }
        idx &+= 1
    }
    return sp == 1 ? UInt16(stack[0]) : 2
}

private func cqIsSimpleNonCSSWideIdent(_ bytes: Span<UInt8>) -> Bool {
    let count = bytes.count
    guard count > 0 else { return false }
    let start = bytes[0] == 0x2D ? 1 : 0
    guard start < count else { return false }
    let first = bytes[start]
    guard (first >= 0x41 && first <= 0x5A) || (first >= 0x61 && first <= 0x7A) || first == 0x5F else {
        return false
    }
    var i = start &+ 1
    while i < count {
        let c = bytes[i]
        if !((c >= 0x41 && c <= 0x5A) || (c >= 0x61 && c <= 0x7A) || (c >= 0x30 && c <= 0x39) || c == 0x5F || c == 0x2D) {
            return false
        }
        i &+= 1
    }
    if count == 5 && (bytes[0] | 0x20) == 0x75 && (bytes[1] | 0x20) == 0x6E && (bytes[2] | 0x20) == 0x73 && (bytes[3] | 0x20) == 0x65 && (bytes[4] | 0x20) == 0x74 {
        return false
    }
    if count == 6 && (bytes[0] | 0x20) == 0x72 && (bytes[1] | 0x20) == 0x65 && (bytes[2] | 0x20) == 0x76 && (bytes[3] | 0x20) == 0x65 && (bytes[4] | 0x20) == 0x72 && (bytes[5] | 0x20) == 0x74 {
        return false
    }
    if count == 7 {
        let b0 = bytes[0] | 0x20
        if b0 == 0x69 {
            let b1 = bytes[1] | 0x20
            if b1 == 0x6E && (bytes[2] | 0x20) == 0x69 && (bytes[3] | 0x20) == 0x74 && (bytes[4] | 0x20) == 0x69 && (bytes[5] | 0x20) == 0x61 && (bytes[6] | 0x20) == 0x6C {
                return false
            }
            if b1 == 0x6E && (bytes[2] | 0x20) == 0x68 && (bytes[3] | 0x20) == 0x65 && (bytes[4] | 0x20) == 0x72 && (bytes[5] | 0x20) == 0x69 && (bytes[6] | 0x20) == 0x74 {
                return false
            }
        }
    }
    if count == 12 && (bytes[0] | 0x20) == 0x72 && (bytes[1] | 0x20) == 0x65 && (bytes[2] | 0x20) == 0x76 && (bytes[3] | 0x20) == 0x65 && (bytes[4] | 0x20) == 0x72 && (bytes[5] | 0x20) == 0x74 && bytes[6] == 0x2D && (bytes[7] | 0x20) == 0x6C && (bytes[8] | 0x20) == 0x61 && (bytes[9] | 0x20) == 0x79 && (bytes[10] | 0x20) == 0x65 && (bytes[11] | 0x20) == 0x72 {
        return false
    }
    return true
}

func evaluateContainerOrIfQueryWithFacade(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    compiledOps: Span<WebCore.MQ.CompiledQueryOp>,
    envMask: UInt16,
    kind: UInt8,
    statePacked inputPacked: UInt64,
    precomputedWidthPx: Double = -1.0,
    precomputedHeightPx: Double = -1.0,
    precomputedUsedZoom: Double = 1.0
) -> UInt16 {
    if kind == 1 && !compiledOps.isEmpty {
        let statePacked = inputPacked & 0x7F_FFFF
        if statePacked == 0 {
            return 0
        }
        let opCount = compiledOps.count
        if opCount == 1 && compiledOps[0].opcode == CompiledQueryOpcode.styleCustomProperty {
            return UInt16(
                evaluateCQCompiledStyleLeaf(
                    &evaluator,
                    mainOp: compiledOps[0],
                    contOp: nil,
                    statePacked: statePacked
                )
            )
        }
        if opCount == 2
            && compiledOps[0].opcode == CompiledQueryOpcode.styleDataContinuation
            && compiledOps[1].opcode == CompiledQueryOpcode.styleCustomProperty
        {
            return UInt16(
                evaluateCQCompiledStyleLeaf(
                    &evaluator,
                    mainOp: compiledOps[1],
                    contOp: compiledOps[0],
                    statePacked: statePacked
                )
            )
        }
        return evaluateCQCompiledFastPath(
            &evaluator,
            compiledOps: compiledOps,
            envMask: envMask,
            reqFlags: UInt8(truncatingIfNeeded: (inputPacked >> 24) & 0x1F),
            statePacked: statePacked,
            precomputedWidthPx: precomputedWidthPx,
            precomputedHeightPx: precomputedHeightPx,
            precomputedUsedZoom: precomputedUsedZoom
        )
    }
    return evaluateContainerOrIfSlowPath(
        &evaluator,
        envMask: envMask,
        kind: kind,
        statePacked: inputPacked
    )
}

@inline(never)
private func evaluateContainerOrIfSlowPath(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    envMask: UInt16,
    kind: UInt8,
    statePacked inputPacked: UInt64
) -> UInt16 {
    let hint: UInt32 = (inputPacked & (1 << 63)) != 0 ? UInt32(truncatingIfNeeded: inputPacked >> 35) : 0
    let basePacked: UInt64
    if kind == 1 {
        let bound = inputPacked & 0x7F_FFFF
        if bound == 0 {
            return 0
        }
        if hint == 0 && evaluator.stringAt(0).isEmpty() && !evaluator.stringAt(1).isEmpty() {
            return 1
        }
        basePacked = bound
    } else {
        basePacked = inputPacked
    }

    let cqParserFlags = UInt8((inputPacked >> 32) & 3)
    let scrollStateEnabled: Bool
    if cqParserFlags == 0 && ((basePacked >> 5) & 1) != 0 {
        scrollStateEnabled = true
    } else {
        scrollStateEnabled = (cqParserFlags & 1) != 0
    }
    let treeCountingEnabled = (cqParserFlags & 2) != 0
    let parserFlags: UInt8 = (scrollStateEnabled ? 1 : 0) | (treeCountingEnabled ? 2 : 0)

    let targetCondition: CQCondition
    let mask: UInt16
    if kind != 2, hint != 0, let hit = lookupCompiledCQByHint(hint, parserFlags: parserFlags) {
        targetCondition = hit.condition
        mask = hit.envMask
    } else {
        let rawCond = evaluator.stringAt(0)
        if kind != 2 && rawCond.isEmpty() && !evaluator.stringAt(1).isEmpty() {
            return 1
        }
        let condText = cqSwiftString(from: rawCond)
        if kind != 2, let compiled = lookupCompiledCQCondition(condText, parserFlags: parserFlags) {
            targetCondition = compiled.condition
            mask = compiled.envMask
        } else {
            var cursor = CQTokenCursor(source: condText)
            guard
                let parsedCond = cqConsumeCondition(
                    &cursor,
                    inFunction: nil,
                    scrollStateEnabled: scrollStateEnabled,
                    treeCountingEnabled: treeCountingEnabled,
                    requireEndOfInput: true
                ),
                cursor.atEnd
            else {
                return kind == 2 ? UInt16(CQIfConditionResult.invalid.rawValue) : 2
            }
            var computedMask: UInt16 = 0
            classifyCQConditionEnv(parsedCond, into: &computedMask)
            if kind != 2 {
                var propNames: Set<Swift.String>?
                var hasGeneralEnclosed = false
                cqCollectConditionQueries(
                    parsedCond,
                    customPropertyNames: &propNames,
                    hasGeneralEnclosed: &hasGeneralEnclosed
                )
                if !hasGeneralEnclosed {
                    let entry = CompiledCQEntry(
                        condition: parsedCond,
                        customPropertyNames: propNames.map(Array.init) ?? [],
                        text: condText,
                        envMask: computedMask
                    )
                    storeCompiledCQCondition(parserFlags: parserFlags, entry: entry)
                }
            }
            targetCondition = parsedCond
            mask = computedMask
        }
    }

    let effectiveMask = envMask != 0 ? envMask : mask
    let statePacked = ((effectiveMask & cqFlagNeedsScrollState) != 0) ? (basePacked | evaluator.extraFlags(0)) : basePacked

    var metrics = CQConversionMetrics()
    metrics.treeCountingEnabled = treeCountingEnabled
    let sizeAxesMask: UInt16 =
        cqFlagNeedsWidth | cqFlagNeedsHeight | cqFlagNeedsInlineSize | cqFlagNeedsBlockSize
    if (statePacked & (1 << 21)) != 0
        || (effectiveMask & (sizeAxesMask | cqFlagNeedsZoom | cqFlagNeedsElemFont | cqFlagNeedsRootFont)) != 0
    {
        let zoom = evaluator.metricAt(8)
        metrics.usedZoom = zoom > 0.0 ? zoom : 1.0
    }
    var loadedMask: UInt16 = 0
    cqPopulateMetrics(
        neededMask: effectiveMask,
        into: &metrics,
        loadedMask: &loadedMask,
        evaluator: &evaluator
    )

    metrics.isViewportHorizontalWritingMode = ((statePacked >> 6) & 1) != 0
    metrics.isOuterContainerHorizontalWritingMode = ((statePacked >> 7) & 1) != 0

    var context = CQFeatureEvaluationContext()
    context.metrics = metrics
    context.loadedMetricsMask = loadedMask
    context.mqContextFlags = UInt8((inputPacked >> 34) & 7)
    context.hasRenderBox = (kind != 2) && ((statePacked & (1 << 0)) != 0)
    context.hasParentInRenderTree = (statePacked & (1 << 1)) != 0
    context.hasEligibleContainmentForSizeQuery = (statePacked & (1 << 2)) != 0
    context.hasParentStyle = (statePacked & (1 << 4)) != 0
    let blockFlowRaw = UInt8((statePacked >> 8) & 0x0F)
    context.writingMode = CQWritingMode(
        blockFlow: CQWritingModeBlockFlow(rawValue: blockFlowRaw) ?? .horizontalTb,
        isInlineLTR: (statePacked & (1 << 3)) != 0
    )
    if kind != 2 && (effectiveMask & sizeAxesMask) != 0 {
        let isHoriz = context.writingMode.isHorizontal
        let needW =
            (effectiveMask & cqFlagNeedsWidth) != 0
            || (isHoriz
                ? (effectiveMask & cqFlagNeedsInlineSize) != 0
                : (effectiveMask & cqFlagNeedsBlockSize) != 0)
        let needH =
            (effectiveMask & cqFlagNeedsHeight) != 0
            || (isHoriz
                ? (effectiveMask & cqFlagNeedsBlockSize) != 0
                : (effectiveMask & cqFlagNeedsInlineSize) != 0)
        let widthPx = needW ? evaluator.metricAt(3) : 0.0
        let heightPx = needH ? evaluator.metricAt(4) : 0.0
        context.physicalSize = CQLayoutSize(
            width: CQLayoutUnit(px: widthPx >= 0.0 ? widthPx : 0.0),
            height: CQLayoutUnit(px: heightPx >= 0.0 ? heightPx : 0.0)
        )
    }
    if (effectiveMask & cqFlagNeedsScrollState) != 0 {
        let sEdges = UInt8((statePacked >> 12) & 0x0F)
        let sDirs = UInt8((statePacked >> 16) & 0x0F)
        context.scrollState = CQScrollStateSnapshot(
            scrollableEdges: CQRectEdgesBool(
                top: (sEdges & 1) != 0,
                right: (sEdges & 2) != 0,
                bottom: (sEdges & 4) != 0,
                left: (sEdges & 8) != 0
            ),
            scrolledDirections: CQRectEdgesBool(
                top: (sDirs & 1) != 0,
                right: (sDirs & 2) != 0,
                bottom: (sDirs & 4) != 0,
                left: (sDirs & 8) != 0
            )
        )
    }

    var tainted = false
    let res = cqEvaluateConditionWithFacade(
        targetCondition,
        context: &context,
        evaluator: &evaluator,
        isIfQuery: kind == 2,
        tainted: &tainted
    )
    if kind == 2 {
        let branchRes: CQIfConditionResult = (res == .trueResult) ? .trueResult : .falseResult
        return UInt16(branchRes.rawValue | (tainted ? 0x10 : 0))
    }
    switch res {
    case .falseResult: return 0
    case .trueResult: return 1
    case .unknown: return 2
    }
}
