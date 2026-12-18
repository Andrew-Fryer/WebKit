// Copyright (C) 2009-2020 Apple Inc. All rights reserved.
// Copyright (C) 2020 Alexey Shvayka <shvaikalesh@gmail.com>.
// Copyright (C) 2025 Tetsuharu Ohzeki <tetsuharu.ohzeki@gmail.com>.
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

/// The character classes a pattern can name with an escape or with `.`.
enum RegularExpressionBuiltInCharacterClass {
    case digit
    case space
    case word
    case dot
}

/// The syntax errors of a regular expression without flags.
enum RegularExpressionSyntaxError: Error {
    case patternTooLarge
    case quantifierOutOfOrder
    case quantifierWithoutAtom
    case quantifierTooLarge
    case cantQuantifyAtom
    case missingParentheses
    case parenthesesUnmatched
    case parenthesesTypeInvalid
    case invalidGroupName
    case duplicateGroupName
    case characterClassUnmatched
    case characterClassRangeOutOfOrder
    case escapeUnterminated
    case invalidUnicodeEscape
    case invalidUnicodeCodePointEscape
    case invalidNamedBackReference
    case invalidRegularExpressionModifier
    case tooManyCaptures
}

/// Receives the terms of a pattern in order, as JavaScriptCore's regular expression parser reports them.
///
/// Following an atom a quantifyAtom() call may occur to indicate that the previous
/// atom should be quantified.  In the case of atoms described across multiple
/// calls (parentheses and character classes) the call to quantifyAtom() will come
/// after the call to the atom*End() method, never after atom*Begin().
///
/// Character classes may either be described by a single call to
/// atomBuiltInCharacterClass(), or by a sequence of atomCharacterClass*() calls.
/// In the latter case, ...Begin() will be called, followed by a sequence of
/// calls to ...Atom(), ...Range(), and ...BuiltIn(), followed by a call to ...End().
protocol RegularExpressionSyntaxDelegate: ~Copyable {
    mutating func atomPatternCharacter(_ character: UInt32)
    mutating func atomBuiltInCharacterClass(_ characterClass: RegularExpressionBuiltInCharacterClass, inverted: Bool)
    mutating func quantifyAtom(minimum: UInt32, maximum: UInt32, greedy: Bool)
    mutating func atomNamedBackReference(_ name: [UInt32])
    mutating func assertionBOL()
    mutating func assertionEOL()
    mutating func assertionWordBoundary(inverted: Bool)
    mutating func atomCharacterClassBegin(inverted: Bool)
    mutating func atomCharacterClassAtom(_ character: UInt32)
    mutating func atomCharacterClassRange(_ first: UInt32, _ last: UInt32)
    mutating func atomCharacterClassBuiltIn(_ characterClass: RegularExpressionBuiltInCharacterClass, inverted: Bool)
    mutating func atomCharacterClassEnd()
    mutating func atomParenthesesSubpatternBegin(capturing: Bool, name: [UInt32]?)
    mutating func atomParentheticalAssertionBegin(inverted: Bool, backward: Bool)
    mutating func atomParentheticalModifierBegin()
    mutating func atomParenthesesEnd()
    mutating func disjunction()
}

// Outside the generic parser, so that the parser's stack of these is not an array of a generic type, whose metadata
// would be made at run time.
private enum ParenthesesType {
    case subpattern
    case assertion
    case lookbehindAssertion
}

/// The parser's limits, outside the generic parser so that they can be stored constants.
enum RegularExpressionSyntax {
    static let quantifyInfinite = UInt32.max

    // Derived from V8's configuration.
    fileprivate static let maxCapturesCount: UInt32 = (1 << 16) / 2
    // Derived by empirical testing of compile time in PCRE and WREC.
    fileprivate static let maxPatternSize = 1024 * 1024
    fileprivate static let quantifyInfinite64 = UInt64.max
}

// FIXME: Use JavaScriptCore's YarrParser when a Swift type can be a C++ template's delegate.
/// A parser of JavaScript regular expression syntax without flags, with no numbered back references and no named
/// forward references: a decimal escape is always an octal or identity escape, and `\k` names a group only after it.
struct RegularExpressionSyntaxParser<Delegate: RegularExpressionSyntaxDelegate & ~Copyable>: ~Copyable {
    private enum TokenType {
        case notAtom
        case atom
        case lookbehind
    }

    /// An escape in a character class.
    private enum ClassEscape {
        case character(UInt32)
        case builtInCharacterClass(RegularExpressionBuiltInCharacterClass, inverted: Bool)
    }

    /// An escape outside a character class.
    private enum Escape {
        case classEscape(ClassEscape)
        case wordBoundary(inverted: Bool)
        case namedBackReference([UInt32])
    }

    private var delegate: Delegate
    private let pattern: [Unicode.Scalar]
    private var index = 0
    private var numberOfCaptures: UInt32 = 0
    private var hasIdentityEscapeK = false
    private var parenthesesStack: [ParenthesesType] = []
    private var namedCaptureGroups = NamedCaptureGroups()

    init(pattern: [Unicode.Scalar], delegate: consuming Delegate) {
        self.pattern = pattern
        self.delegate = delegate
    }

    /// The delegate, once the parser is done with it.
    consuming func takeDelegate() -> Delegate {
        delegate
    }

    mutating func parse() throws(RegularExpressionSyntaxError) {
        if pattern.count > RegularExpressionSyntax.maxPatternSize {
            throw .patternTooLarge
        }

        var lastTokenType = TokenType.notAtom

        while !atEndOfPattern {
            switch peek() {
            case "|":
                consume()
                delegate.disjunction()
                lastTokenType = .notAtom
                namedCaptureGroups.nextAlternative()
            case "(":
                try parseParenthesesBegin()
                lastTokenType = .notAtom
            case ")":
                lastTokenType = try parseParenthesesEnd()
            case "^":
                consume()
                delegate.assertionBOL()
                lastTokenType = .notAtom
            case "$":
                consume()
                delegate.assertionEOL()
                lastTokenType = .notAtom
            case ".":
                consume()
                delegate.atomBuiltInCharacterClass(.dot, inverted: false)
                lastTokenType = .atom
            case "[":
                try parseCharacterClass()
                lastTokenType = .atom
            case "\\":
                lastTokenType = try parseAtomEscape()
            case "*":
                consume()
                try parseQuantifier(after: lastTokenType, minimum: 0, maximum: RegularExpressionSyntax.quantifyInfinite)
                lastTokenType = .notAtom
            case "+":
                consume()
                try parseQuantifier(after: lastTokenType, minimum: 1, maximum: RegularExpressionSyntax.quantifyInfinite)
                lastTokenType = .notAtom
            case "?":
                consume()
                try parseQuantifier(after: lastTokenType, minimum: 0, maximum: 1)
                lastTokenType = .notAtom
            case "{":
                if try parseBracedQuantifier(after: lastTokenType) {
                    lastTokenType = .notAtom
                    break
                }
                delegate.atomPatternCharacter(consume().value)
                lastTokenType = .atom
            default:
                delegate.atomPatternCharacter(consume().value)
                lastTokenType = .atom
            }
        }

        if !parenthesesStack.isEmpty {
            throw .missingParentheses
        }

        if hasIdentityEscapeK && !namedCaptureGroups.isEmpty {
            throw .invalidNamedBackReference
        }
    }

    // MARK: Quantifiers

    private mutating func parseQuantifier(
        after lastTokenType: TokenType,
        minimum: UInt32,
        maximum: UInt32
    ) throws(RegularExpressionSyntaxError) {
        switch lastTokenType {
        case .atom:
            delegate.quantifyAtom(minimum: minimum, maximum: maximum, greedy: !tryConsume("?"))
        case .lookbehind:
            throw .cantQuantifyAtom
        case .notAtom:
            throw .quantifierWithoutAtom
        }
    }

    /// Parses `{n}`, `{n,}` or `{n,m}`; returns false with nothing consumed when the brace starts no quantifier.
    private mutating func parseBracedQuantifier(after lastTokenType: TokenType) throws(RegularExpressionSyntaxError) -> Bool {
        let state = index
        consume()
        guard peekIsDigit else {
            index = state
            return false
        }

        let minimum = consumeNumber64()
        var maximum = minimum
        if tryConsume(",") {
            maximum = peekIsDigit ? consumeNumber64() : RegularExpressionSyntax.quantifyInfinite64
        }
        guard tryConsume("}") else {
            index = state
            return false
        }

        if minimum == RegularExpressionSyntax.quantifyInfinite64 {
            throw .quantifierTooLarge
        }
        if minimum > maximum {
            throw .quantifierOutOfOrder
        }

        let quantifyInfinite = UInt64(RegularExpressionSyntax.quantifyInfinite)
        try parseQuantifier(
            after: lastTokenType,
            minimum: UInt32(min(minimum, quantifyInfinite)),
            maximum: UInt32(min(maximum, quantifyInfinite))
        )
        return true
    }

    // MARK: Parentheses

    private mutating func parseParenthesesBegin() throws(RegularExpressionSyntaxError) {
        consume()

        var type = ParenthesesType.subpattern
        if tryConsume("?") {
            guard !atEndOfPattern else {
                throw .parenthesesTypeInvalid
            }

            switch peek() {
            case ":":
                consume()
                delegate.atomParenthesesSubpatternBegin(capturing: false, name: nil)
            case "=", "!":
                let inverted = consume() == "!"
                delegate.atomParentheticalAssertionBegin(inverted: inverted, backward: false)
                type = .assertion
            case "<":
                consume()
                if let groupName = try tryConsumeGroupName() {
                    if hasIdentityEscapeK {
                        throw .invalidNamedBackReference
                    }
                    guard namedCaptureGroups.add(groupName) else {
                        throw .duplicateGroupName
                    }
                    delegate.atomParenthesesSubpatternBegin(capturing: true, name: groupName)
                    try countCapture()
                } else if !atEndOfPattern, peek() == "=" || peek() == "!" {
                    let inverted = consume() == "!"
                    delegate.atomParentheticalAssertionBegin(inverted: inverted, backward: true)
                    type = .lookbehindAssertion
                } else {
                    throw .invalidGroupName
                }
            case "-", "i", "m", "s":
                try parseModifiers()
            default:
                throw .parenthesesTypeInvalid
            }
        } else {
            delegate.atomParenthesesSubpatternBegin(capturing: true, name: nil)
            try countCapture()
        }

        parenthesesStack.append(type)
        namedCaptureGroups.pushParenthesis()
    }

    /// Parses the modifiers of `(?ims-ims:`, which the syntax checks but nothing here applies.
    private mutating func parseModifiers() throws(RegularExpressionSyntaxError) {
        var set: Set<Unicode.Scalar> = []
        var unset: Set<Unicode.Scalar> = []
        var hasHitNegation = false
        var lastError: RegularExpressionSyntaxError?
        // consume characters until :
        while !atEndOfPattern {
            let character = consume()
            if character == ":" {
                break
            }
            switch character {
            case "-":
                if hasHitNegation {
                    lastError = .invalidRegularExpressionModifier
                }
                hasHitNegation = true
            case "i", "m", "s":
                // It is a Syntax Error if the source text matched by RegularExpressionModifiers contains the same code point more than once
                let isNew = hasHitNegation ? unset.insert(character).inserted : set.insert(character).inserted
                if !isNew {
                    lastError = .invalidRegularExpressionModifier
                }
            default:
                lastError = .parenthesesTypeInvalid
            }
        }
        if let lastError {
            throw lastError
        }

        // we've consumed (?<flags>:

        delegate.atomParentheticalModifierBegin()
        // It is a Syntax Error if any code point in the source text matched by the first RegularExpressionModifiers is also contained in the source text matched by the second RegularExpressionModifiers.
        if !set.isDisjoint(with: unset) {
            throw .invalidRegularExpressionModifier
        }
        // It is a Syntax Error if the source text matched by the first RegularExpressionModifiers and the source text matched by the second RegularExpressionModifiers are both empty.
        if set.isEmpty && unset.isEmpty {
            throw .invalidRegularExpressionModifier
        }
    }

    private mutating func parseParenthesesEnd() throws(RegularExpressionSyntaxError) -> TokenType {
        consume()

        guard let type = parenthesesStack.popLast() else {
            throw .parenthesesUnmatched
        }

        delegate.atomParenthesesEnd()
        namedCaptureGroups.popParenthesis()
        return type == .lookbehindAssertion ? .lookbehind : .atom
    }

    private mutating func countCapture() throws(RegularExpressionSyntaxError) {
        numberOfCaptures += 1
        if numberOfCaptures > RegularExpressionSyntax.maxCapturesCount {
            throw .tooManyCaptures
        }
    }

    // MARK: Character classes

    private mutating func parseCharacterClass() throws(RegularExpressionSyntaxError) {
        consume()

        var characterClass = CharacterClassConstructor()
        delegate.atomCharacterClassBegin(inverted: tryConsume("^"))

        while !atEndOfPattern {
            switch peek() {
            case "]":
                consume()
                characterClass.end(&delegate)
                return
            case "\\":
                switch try parseClassEscape() {
                case .character(let character):
                    try characterClass.add(character, hyphenIsRange: false, &delegate)
                case .builtInCharacterClass(let builtIn, let inverted):
                    characterClass.add(builtIn, inverted: inverted, &delegate)
                }
            default:
                try characterClass.add(consume().value, hyphenIsRange: true, &delegate)
            }
        }

        throw .characterClassUnmatched
    }

    /// Detects the ranges of a character class, as JavaScriptCore's character class construction does.
    private struct CharacterClassConstructor {
        private enum State {
            case empty
            case cachedCharacter(UInt32)
            case cachedCharacterHyphen(UInt32)
            case afterCharacterClass
            case afterCharacterClassHyphen
        }

        private static var hyphen: UInt32 { ("-" as Unicode.Scalar).value }

        private var state = State.empty

        mutating func add(_ character: UInt32, hyphenIsRange: Bool, _ delegate: inout Delegate) throws(RegularExpressionSyntaxError) {
            switch state {
            case .afterCharacterClass:
                // Following a built-in character class we need look out for a hyphen.
                // We're looking for invalid ranges, such as /[\d-x]/ or /[\d-\d]/.
                // If we see a hyphen following a character class then unlike usual
                // we'll report it to the delegate immediately, and put ourself into
                // a poisoned state. In a unicode pattern, any following calls to add
                // another character or character class will result in syntax error.
                // A hypen following a character class is itself valid, but only at
                // the end of a regex.
                if hyphenIsRange && character == Self.hyphen {
                    delegate.atomCharacterClassAtom(character)
                    state = .afterCharacterClassHyphen
                } else {
                    state = .cachedCharacter(character)
                }
            case .empty:
                state = .cachedCharacter(character)
            case .cachedCharacter(let cached):
                if hyphenIsRange && character == Self.hyphen {
                    state = .cachedCharacterHyphen(cached)
                } else {
                    delegate.atomCharacterClassAtom(cached)
                    state = .cachedCharacter(character)
                }
            case .cachedCharacterHyphen(let cached):
                if character < cached {
                    throw .characterClassRangeOutOfOrder
                }
                delegate.atomCharacterClassRange(cached, character)
                state = .empty
            case .afterCharacterClassHyphen:
                delegate.atomCharacterClassAtom(character)
                state = .empty
            }
        }

        mutating func add(_ builtIn: RegularExpressionBuiltInCharacterClass, inverted: Bool, _ delegate: inout Delegate) {
            switch state {
            case .cachedCharacter(let cached):
                delegate.atomCharacterClassAtom(cached)
                delegate.atomCharacterClassBuiltIn(builtIn, inverted: inverted)
                state = .afterCharacterClass
            case .empty, .afterCharacterClass:
                delegate.atomCharacterClassBuiltIn(builtIn, inverted: inverted)
                state = .afterCharacterClass
            case .cachedCharacterHyphen(let cached):
                // If we hit either of these cases, we have an invalid range that
                // looks something like /[a-\d]/ or /[\d-\d]/.
                // Since ES2015, this should be syntax error in a unicode pattern,
                // yet gracefully handled in a regular regex to avoid breaking the web.
                // Effectively we handle the hyphen as if it was (implicitly) escaped,
                // e.g. /[\d-a-z]/ is treated as /[\d\-a\-z]/.
                // See usages of CharacterRangeOrUnion abstract op in
                // https://tc39.es/ecma262/#sec-regular-expression-patterns-semantics
                delegate.atomCharacterClassAtom(cached)
                delegate.atomCharacterClassAtom(Self.hyphen)
                delegate.atomCharacterClassBuiltIn(builtIn, inverted: inverted)
                state = .empty
            case .afterCharacterClassHyphen:
                delegate.atomCharacterClassBuiltIn(builtIn, inverted: inverted)
                state = .empty
            }
        }

        func end(_ delegate: inout Delegate) {
            switch state {
            case .cachedCharacter(let cached):
                delegate.atomCharacterClassAtom(cached)
            case .cachedCharacterHyphen(let cached):
                delegate.atomCharacterClassAtom(cached)
                delegate.atomCharacterClassAtom(Self.hyphen)
            case .empty, .afterCharacterClass, .afterCharacterClassHyphen:
                break
            }
            delegate.atomCharacterClassEnd()
        }
    }

    // MARK: Escapes

    private mutating func parseAtomEscape() throws(RegularExpressionSyntaxError) -> TokenType {
        switch try parseEscape() {
        case .classEscape(.character(let character)):
            delegate.atomPatternCharacter(character)
        case .classEscape(.builtInCharacterClass(let builtIn, let inverted)):
            delegate.atomBuiltInCharacterClass(builtIn, inverted: inverted)
        case .wordBoundary(let inverted):
            delegate.assertionWordBoundary(inverted: inverted)
            return .notAtom
        case .namedBackReference(let name):
            delegate.atomNamedBackReference(name)
        }
        return .atom
    }

    private mutating func parseEscape() throws(RegularExpressionSyntaxError) -> Escape {
        let escaped = try consumeBackslash()
        switch escaped {
        case "b":
            consume()
            return .wordBoundary(inverted: false)
        case "B":
            consume()
            return .wordBoundary(inverted: true)
        case "c":
            return .classEscape(.character(consumeControlEscape { $0.isASCIIAlpha }))
        case "k":
            consume()
            let state = index
            if tryConsume("<"), let groupName = try tryConsumeGroupName(), namedCaptureGroups.contains(groupName) {
                return .namedBackReference(groupName)
            }
            index = state
            hasIdentityEscapeK = true
            return .classEscape(.character(escaped.value))
        default:
            return .classEscape(parseCommonEscape(escaped))
        }
    }

    private mutating func parseClassEscape() throws(RegularExpressionSyntaxError) -> ClassEscape {
        let escaped = try consumeBackslash()
        switch escaped {
        case "b":
            consume()
            return .character(0x08)
        case "c":
            // https://tc39.es/ecma262/#prod-annexB-ClassControlLetter
            return .character(consumeControlEscape { $0.isASCIIAlpha || $0.isASCIIDigit || $0 == "_" })
        case "k":
            consume()
            hasIdentityEscapeK = true
            return .character(escaped.value)
        default:
            return parseCommonEscape(escaped)
        }
    }

    /// Consumes the backslash and returns the character after it, which is left for the escape's case to read.
    private mutating func consumeBackslash() throws(RegularExpressionSyntaxError) -> Unicode.Scalar {
        consume()
        guard !atEndOfPattern else {
            throw .escapeUnterminated
        }
        return peek()
    }

    /// The value of a `\c` escape, consumed with its control letter, when `isControl` accepts the letter after the
    /// `c`; otherwise a backslash, with the `c` left to be read as a character.
    private mutating func consumeControlEscape(_ isControl: (Unicode.Scalar) -> Bool) -> UInt32 {
        let controlIndex = index + 1
        if controlIndex < pattern.count, isControl(pattern[controlIndex]) {
            index = controlIndex + 1
            return pattern[controlIndex].value & 0x1F
        }
        return ("\\" as Unicode.Scalar).value
    }

    /// An escape that means the same in and out of a character class, whose character `escaped` is not yet consumed.
    private mutating func parseCommonEscape(_ escaped: Unicode.Scalar) -> ClassEscape {
        switch escaped {
        case "d", "D":
            consume()
            return .builtInCharacterClass(.digit, inverted: escaped == "D")
        case "s", "S":
            consume()
            return .builtInCharacterClass(.space, inverted: escaped == "S")
        case "w", "W":
            consume()
            return .builtInCharacterClass(.word, inverted: escaped == "W")
        case "0":
            consume()
            return .character(peekIsDigit ? consumeOctal(count: 2) : 0)
        case "1"..."7":
            // For non-Unicode patterns, invalid backreferences are parsed as octal or decimal escapes.
            return .character(consumeOctal(count: 3))
        case "f":
            consume()
            return .character(0x0C)
        case "n":
            consume()
            return .character(0x0A)
        case "r":
            consume()
            return .character(0x0D)
        case "t":
            consume()
            return .character(0x09)
        case "v":
            consume()
            return .character(0x0B)
        case "x":
            consume()
            return .character(tryConsumeHex(count: 2) ?? escaped.value)
        case "u":
            return .character(tryConsumeUnicodeEscape() ?? escaped.value)
        default:
            consume()
            return .character(escaped.value)
        }
    }

    // MARK: Group names

    private mutating func tryConsumeGroupName() throws(RegularExpressionSyntaxError) -> [UInt32]? {
        guard !atEndOfPattern else {
            return nil
        }

        let state = index
        var character = try tryConsumeIdentifierCharacter()
        if Self.isIdentifierStart(character) {
            var name = [character]
            while !atEndOfPattern {
                character = try tryConsumeIdentifierCharacter()
                if character == (">" as Unicode.Scalar).value {
                    return name
                }
                guard Self.isIdentifierPart(character) else {
                    break
                }
                name.append(character)
            }
        }

        index = state
        return nil
    }

    private mutating func tryConsumeIdentifierCharacter() throws(RegularExpressionSyntaxError) -> UInt32 {
        if tryConsume("\\") {
            return try consumeGroupNameUnicodeEscape()
        }

        return consume().value
    }

    /// Parses a `\u` escape in a group name.
    ///
    /// The escape is `\uXXXX`, `\u{X...}` or a surrogate pair of `\uXXXX` escapes; the backslash is already consumed.
    private mutating func consumeGroupNameUnicodeEscape() throws(RegularExpressionSyntaxError) -> UInt32 {
        guard tryConsume("u"), !atEndOfPattern else {
            throw .invalidUnicodeEscape
        }

        if tryConsume("{") {
            var codePoint: UInt32 = 0
            repeat {
                guard !atEndOfPattern, let digit = peek().asciiHexValue else {
                    throw .invalidUnicodeCodePointEscape
                }
                consume()
                codePoint = codePoint << 4 | digit
                if codePoint > 0x10FFFF {
                    throw .invalidUnicodeCodePointEscape
                }
            } while !atEndOfPattern && peek() != "}"

            guard tryConsume("}") else {
                throw .invalidUnicodeCodePointEscape
            }
            return codePoint
        }

        guard let codeUnit = tryConsumeHex(count: 4) else {
            throw .invalidUnicodeEscape
        }

        // If we have the first of a surrogate pair, look for the second.
        if Unicode.UTF16.isLeadSurrogate(UInt16(codeUnit)) && pattern.count - index >= 6 && peek() == "\\" {
            let state = index
            consume()
            if tryConsume("u"), let trail = tryConsumeHex(count: 4), Unicode.UTF16.isTrailSurrogate(UInt16(trail)) {
                return Self.supplementary(lead: codeUnit, trail: trail)
            }
            index = state
        }
        return codeUnit
    }

    /// Parses a `\uXXXX` escape outside a group name.
    ///
    /// The backslash is already consumed. Returns nil, with the `u` consumed, when the escape is an identity escape.
    private mutating func tryConsumeUnicodeEscape() -> UInt32? {
        guard tryConsume("u"), !atEndOfPattern else {
            return nil
        }
        return tryConsumeHex(count: 4)
    }

    private static func supplementary(lead: UInt32, trail: UInt32) -> UInt32 {
        0x10000 + ((lead - 0xD800) << 10) + (trail - 0xDC00)
    }

    private static func isIdentifierStart(_ character: UInt32) -> Bool {
        guard let scalar = Unicode.Scalar(character) else {
            return false
        }
        switch scalar.properties.generalCategory {
        case .uppercaseLetter, .lowercaseLetter, .titlecaseLetter, .modifierLetter, .otherLetter:
            return true
        default:
            return scalar == "_" || scalar == "$"
        }
    }

    private static func isIdentifierPart(_ character: UInt32) -> Bool {
        guard let scalar = Unicode.Scalar(character) else {
            return false
        }
        if isIdentifierStart(character) || scalar == "\u{200C}" || scalar == "\u{200D}" {
            return true
        }
        switch scalar.properties.generalCategory {
        case .nonspacingMark, .spacingMark, .decimalNumber, .connectorPunctuation:
            return true
        default:
            return false
        }
    }

    // MARK: Reading the pattern

    private var atEndOfPattern: Bool {
        index == pattern.count
    }

    private var peekIsDigit: Bool {
        !atEndOfPattern && peek().isASCIIDigit
    }

    private var peekDigit: UInt32? {
        peekIsDigit ? peek().value - 0x30 : nil
    }

    private func peek() -> Unicode.Scalar {
        pattern[index]
    }

    @discardableResult
    private mutating func consume() -> Unicode.Scalar {
        defer { index += 1 }
        return pattern[index]
    }

    private mutating func tryConsume(_ character: Unicode.Scalar) -> Bool {
        guard !atEndOfPattern, peek() == character else {
            return false
        }
        index += 1
        return true
    }

    /// Returns `quantifyInfinite64` when the number does not fit in 64 bits.
    private mutating func consumeNumber64() -> UInt64 {
        var number: UInt64 = 0
        var overflowed = false
        while let digit = peekDigit {
            consume()
            let (product, productOverflow) = number.multipliedReportingOverflow(by: 10)
            let (sum, sumOverflow) = product.addingReportingOverflow(UInt64(digit))
            overflowed = overflowed || productOverflow || sumOverflow
            number = sum
        }
        return overflowed ? RegularExpressionSyntax.quantifyInfinite64 : number
    }

    // https://tc39.es/ecma262/#prod-annexB-LegacyOctalEscapeSequence
    private mutating func consumeOctal(count: Int) -> UInt32 {
        var octal: UInt32 = 0
        for _ in 0..<count {
            guard octal < 32, !atEndOfPattern, ("0"..."7").contains(peek()) else {
                break
            }
            octal = octal * 8 + consume().value - 0x30
        }
        return octal
    }

    private mutating func tryConsumeHex(count: Int) -> UInt32? {
        let state = index
        var value: UInt32 = 0
        for _ in 0..<count {
            guard !atEndOfPattern, let digit = peek().asciiHexValue else {
                index = state
                return nil
            }
            consume()
            value = value << 4 | digit
        }
        return value
    }
}

extension Unicode.Scalar {
    fileprivate var isASCIIDigit: Bool {
        ("0"..."9").contains(self)
    }

    fileprivate var isASCIIAlpha: Bool {
        ("a"..."z").contains(self) || ("A"..."Z").contains(self)
    }

    fileprivate var asciiHexValue: UInt32? {
        switch self {
        case "0"..."9":
            value - 0x30
        case "a"..."f":
            value - 0x61 + 10
        case "A"..."F":
            value - 0x41 + 10
        default:
            nil
        }
    }
}

/// The names of the capture groups, and which of them a back reference at the current position can name.
private struct NamedCaptureGroups {
    // Names seen in the whole expression up to this point.
    private var captureGroupNames: Set<[UInt32]> = []
    // All active names from prior alternatives at this nesting level.
    private var nestedCaptureGroupNames: [Set<[UInt32]>] = [[]]
    // Names seen in containing disjunction / alternative and the current alternative.
    private var activeCaptureGroupNames: [Set<[UInt32]>] = [[]]

    var isEmpty: Bool {
        captureGroupNames.isEmpty
    }

    func contains(_ name: [UInt32]) -> Bool {
        captureGroupNames.contains(name)
    }

    mutating func nextAlternative() {
        let last = activeCaptureGroupNames.count - 1
        nestedCaptureGroupNames[nestedCaptureGroupNames.count - 1].formUnion(activeCaptureGroupNames[last])
        activeCaptureGroupNames[last] = []

        // For nested parenthesis, we need to seed the new alternative with the already seen
        // named captures from the containing alternative.
        if activeCaptureGroupNames.count > 1 {
            activeCaptureGroupNames[last].formUnion(activeCaptureGroupNames[last - 1])
        }
    }

    mutating func pushParenthesis() {
        nestedCaptureGroupNames.append([])
        activeCaptureGroupNames.append(activeCaptureGroupNames[activeCaptureGroupNames.count - 1])
    }

    mutating func popParenthesis() {
        let active = activeCaptureGroupNames.removeLast()
        var nested = nestedCaptureGroupNames.removeLast()
        nested.formUnion(active)

        // Add all the names seen in this parenthesis to the containing alternative.
        activeCaptureGroupNames[activeCaptureGroupNames.count - 1].formUnion(nested)
    }

    /// Returns false when the current alternative already has a group of that name.
    mutating func add(_ name: [UInt32]) -> Bool {
        captureGroupNames.insert(name)

        // If the name is not new, the caller should flag a syntax error.
        return activeCaptureGroupNames[activeCaptureGroupNames.count - 1].insert(name).inserted
    }
}
