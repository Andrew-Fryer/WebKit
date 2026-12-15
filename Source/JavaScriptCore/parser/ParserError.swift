//  Copyright (C) 1999-2001 Harri Porten (porten@kde.org)
//  Copyright (C) 2001 Peter Kelly (pmk@post.com)
//  Copyright (C) 2003-2023 Apple Inc. All rights reserved.
//  Copyright (C) 2003-2024 Apple Inc. All rights reserved.
//  Copyright (C) 2026 Apple Inc. All rights reserved.
//
//  This library is free software; you can redistribute it and/or
//  modify it under the terms of the GNU Library General Public
//  License as published by the Free Software Foundation; either
//  version 2 of the License, or (at your option) any later version.
//
//  This library is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//  Library General Public License for more details.
//
//  You should have received a copy of the GNU Library General Public License
//  along with this library; see the file COPYING.LIB.  If not, write to
//  the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
//  Boston, MA 02110-1301, USA.
//

internal import JSCSwiftBoundary

/// A piece of an error message, kept as a value so that a save point can hold the message and the
/// facade's StringBuilder receives it once, when the parse fails.
enum ErrorMessagePart {
    case text(Swift.String)
    /// A literal message's text, as the pointer and length it is: the String is made when the message is printed, and not
    /// each time a save point's backtracking records one.
    case literal(StaticString)
    case identifier(JSC.JSParseIdentifier)
    case number(Int64)
    /// The characters of the provider from `start` to `end`.
    case source(start: Int, end: Int)
    /// The message of a regular expression syntax error: Yarr::ErrorCode's raw value.
    case regularExpressionError(UInt8)
}

/// The unexpected token an error message starts with: which words the message gives it, and where its characters are.
///
/// Nine bytes and no object, so that a failing parse records its token error without allocating; the words and the
/// characters are joined when the message is printed.
struct UnexpectedToken {
    enum Kind: UInt8 {
        case endOfScript
        case unterminatedMultilineComment
        case incompleteUnicodeEscape
        case unterminatedNumericLiteral
        case unterminatedStringLiteral
        case invalidEscape
        case escapedKeyword
        case invalidUnicodeEscape
        case invalidNumericLiteral
        case octal
        case invalidStringLiteral
        case invalidUnicodeEncoding
        case invalidUnicodeCodePoint
        case unrecognized
        case string
        case number
        case reservedIfStrict
        case reserved
        case invalidPrivateName
        case privateName
        case identifier
        case keyword
        case token
    }

    let start: Int32
    let end: Int32
    let kind: Kind

    /// Calls `body` with the words before the token, the token's characters and the words after them.
    func forEachPart(_ body: (ErrorMessagePart) -> Void) {
        let before: Swift.String
        var after: Swift.String = "'"
        switch kind {
        case .endOfScript:
            body(.literal("Unexpected end of script"))
            return
        case .unterminatedMultilineComment:
            body(.literal("Unterminated multiline comment"))
            return
        case .incompleteUnicodeEscape: before = "Incomplete unicode escape in identifier: '"
        case .unterminatedNumericLiteral: before = "Unterminated numeric literal '"
        case .unterminatedStringLiteral: before = "Unterminated string literal '"
        case .invalidEscape: before = "Invalid escape in identifier: '"
        case .escapedKeyword: before = "Unexpected escaped characters in keyword token: '"
        case .invalidUnicodeEscape: before = "Invalid unicode escape in identifier: '"
        case .invalidNumericLiteral: before = "Invalid numeric literal: '"
        case .octal: before = "Invalid use of octal: '"
        case .invalidStringLiteral: before = "Invalid string literal: '"
        case .invalidUnicodeEncoding: before = "Invalid unicode encoding: '"
        case .invalidUnicodeCodePoint: before = "Invalid unicode code point in identifier: '"
        case .unrecognized: before = "Unrecognized token '"
        case .string:
            before = "Unexpected string literal "
            after = ""
        case .number: before = "Unexpected number '"
        case .reservedIfStrict:
            before = "Unexpected use of reserved word '"
            after = "' in strict mode"
        case .reserved: before = "Unexpected use of reserved word '"
        case .invalidPrivateName: before = "Invalid private name '"
        case .privateName:
            before = "Unexpected private name "
            after = ""
        case .identifier: before = "Unexpected identifier '"
        case .keyword: before = "Unexpected keyword '"
        case .token: before = "Unexpected token '"
        }
        body(.text(before))
        body(.source(start: Int(start), end: Int(end)))
        if !after.isEmpty {
            body(.text(after))
        }
    }
}

struct ErrorMessage: ExpressibleByStringLiteral {
    /// A literal message is a pointer and a length, so that the grammar's failure paths build no array; the parts are
    /// made when the message is recorded.
    ///
    /// No case is indirect and none makes an array of its own: a token error and a semantic error hold the caller's
    /// message inline, so that recording one allocates nothing. The largest payload is a StaticString (17 bytes) and an
    /// UnexpectedToken (9 bytes, 4-aligned): 29 bytes, then the tag, so 30 bytes, stride 32.
    enum Storage {
        case literal(StaticString)
        case parts([ErrorMessagePart])
        /// The unexpected token alone.
        case unexpectedToken(UnexpectedToken)
        /// The unexpected token, ". ", the message and ".".
        case tokenError(message: StaticString, token: UnexpectedToken)
        case tokenErrorParts(message: [ErrorMessagePart], token: UnexpectedToken)
        /// The message and ".".
        case semanticError(StaticString)
        case semanticErrorParts([ErrorMessagePart])
    }

    private let storage: Storage

    init(stringLiteral value: StaticString) {
        storage = .literal(value)
    }

    init(_ parts: [ErrorMessagePart]) {
        storage = .parts(parts)
    }

    // A message of several parts, out of line and of fixed arity, so that the array is allocated here and not in each caller's frame.
    @inline(never)
    init(_ a: ErrorMessagePart, _ b: ErrorMessagePart) {
        self.init([a, b])
    }

    @inline(never)
    init(_ a: ErrorMessagePart, _ b: ErrorMessagePart, _ c: ErrorMessagePart) {
        self.init([a, b, c])
    }

    @inline(never)
    init(_ a: ErrorMessagePart, _ b: ErrorMessagePart, _ c: ErrorMessagePart, _ d: ErrorMessagePart) {
        self.init([a, b, c, d])
    }

    @inline(never)
    init(_ a: ErrorMessagePart, _ b: ErrorMessagePart, _ c: ErrorMessagePart, _ d: ErrorMessagePart, _ e: ErrorMessagePart) {
        self.init([a, b, c, d, e])
    }

    init(_ token: UnexpectedToken) {
        storage = .unexpectedToken(token)
    }

    /// Calls `body` with each part in order.
    func forEachPart(_ body: (ErrorMessagePart) -> Void) {
        switch storage {
        case .literal(let text):
            body(.literal(text))
        case .parts(let own):
            for part in own {
                body(part)
            }
        case .unexpectedToken(let token):
            token.forEachPart(body)
        case .tokenError(let message, let token):
            token.forEachPart(body)
            body(.text(". "))
            body(.literal(message))
            body(.text("."))
        case .tokenErrorParts(let message, let token):
            token.forEachPart(body)
            body(.text(". "))
            for part in message {
                body(part)
            }
            body(.text("."))
        case .semanticError(let message):
            body(.literal(message))
            body(.text("."))
        case .semanticErrorParts(let message):
            for part in message {
                body(part)
            }
            body(.text("."))
        }
    }

    /// The parts in order, for a message nested in another.
    @inline(never)
    private var flattenedParts: [ErrorMessagePart] {
        var parts: [ErrorMessagePart] = []
        forEachPart { parts.append($0) }
        return parts
    }

    /// The message followed by a full stop.
    static func semantic(_ message: ErrorMessage) -> ErrorMessage {
        switch message.storage {
        case .literal(let text):
            return ErrorMessage(storage: .semanticError(text))
        case .parts(let parts):
            return ErrorMessage(storage: .semanticErrorParts(parts))
        case .unexpectedToken, .tokenError, .tokenErrorParts, .semanticError, .semanticErrorParts:
            return ErrorMessage(storage: .semanticErrorParts(message.flattenedParts))
        }
    }

    /// The unexpected token, then the message.
    static func tokenError(_ token: UnexpectedToken, message: ErrorMessage) -> ErrorMessage {
        switch message.storage {
        case .literal(let text):
            return ErrorMessage(storage: .tokenError(message: text, token: token))
        case .parts(let parts):
            return ErrorMessage(storage: .tokenErrorParts(message: parts, token: token))
        case .unexpectedToken, .tokenError, .tokenErrorParts, .semanticError, .semanticErrorParts:
            return ErrorMessage(storage: .tokenErrorParts(message: message.flattenedParts, token: token))
        }
    }

    private init(storage: Storage) {
        self.storage = storage
    }

    var isEmpty: Bool {
        switch storage {
        case .literal(let text): return text.utf8CodeUnitCount == 0
        case .parts(let parts): return parts.isEmpty
        case .unexpectedToken, .tokenError, .tokenErrorParts, .semanticError, .semanticErrorParts: return false
        }
    }
}

extension Parser {
    // MARK: Errors

    var hasError: Bool { errorMessage != nil }

    /// Records the message of the first failure; a later one does not replace it.
    @inline(never)
    mutating func logError(_ message: ErrorMessage) {
        if hasError {
            return
        }
        errorMessage = message
    }

    /// Replaces the message.
    @inline(never)
    mutating func setErrorMessage(_ message: ErrorMessage) {
        errorMessage = message
    }

    /// Records the message and a full stop, unless one is recorded.
    @inline(never)
    mutating func logSemanticError(_ message: ErrorMessage) {
        if hasError {
            return
        }
        errorMessage = .semantic(message)
    }

    /// True when a failure returns before its message is made.
    ///
    /// An error is recorded, or the token is the end of the script or an error token, which report themselves alone.
    /// The message's arguments are not evaluated then (a static block's mode has no functionKindName).
    var failsBeforeMessage: Bool {
        hasError || token.type == .eof || token.type.canBeError
    }

    /// Records the unexpected token, a full stop and the message; an end-of-script or error token reports itself alone.
    @inline(never)
    mutating func logTokenError(_ message: ErrorMessage) {
        if hasError {
            return
        }
        let head = unexpectedToken()
        if token.type != .eof && !token.type.canBeError {
            errorMessage = .tokenError(head, message: message)
        } else {
            errorMessage = ErrorMessage(head)
        }
    }

    /// Records the message with the token and returns the production's null.
    @inline(never)
    mutating func fail<Result: TreeHandle>(_ message: ErrorMessage) -> Result {
        logTokenError(message)
        return .null
    }

    /// Records the message with the token and returns false.
    mutating func fail(_ message: ErrorMessage) -> Bool {
        logTokenError(message)
        return false
    }

    /// Records the unexpected token and returns null.
    @inline(never)
    mutating func failDueToUnexpectedToken<Result: TreeHandle>() -> Result {
        recordUnexpectedToken()
        return .null
    }

    /// Records the unexpected token and returns false.
    mutating func failDueToUnexpectedToken() -> Bool {
        recordUnexpectedToken()
        return false
    }

    @inline(always)
    private mutating func recordUnexpectedToken() {
        if !hasError {
            errorMessage = ErrorMessage(unexpectedToken())
        }
    }

    /// Records the message without the token and returns null.
    @inline(never)
    mutating func semanticFail<Result: TreeHandle>(_ message: ErrorMessage) -> Result {
        logSemanticError(message)
        return .null
    }

    /// Records the message without the token and returns false.
    mutating func semanticFail(_ message: ErrorMessage) -> Bool {
        logSemanticError(message)
        return false
    }

    @inline(always)
    mutating func canRecurse(_ facade: inout JSC.JSParseFacade) -> Bool {
        facade.isSafeToRecurse()
    }

    @inline(never)
    mutating func failForStackOverflow<Result: TreeHandle>() -> Result {
        if hasError {
            return .null
        }
        hasStackOverflow = true
        logSemanticError("Stack exhausted")
        return .null
    }

    /// Appends the message to the facade's StringBuilder, or "Unparseable script" when there is none.
    func flushErrorMessage(_ facade: inout JSC.JSParseFacade) {
        guard let message = errorMessage, !message.isEmpty else {
            appendErrorText("Unparseable script", &facade)
            return
        }
        message.forEachPart { part in
            switch part {
            case .text(let text):
                appendErrorText(text, &facade)
            case .literal(let text):
                appendErrorText(text.description, &facade)
            case .identifier(let identifier):
                facade.appendErrorIdentifier(identifier)
            case .number(let number):
                facade.appendErrorNumber(number)
            case .source(let start, let end):
                Unit.appendPrintedErrorCharacters(charactersBeforeFirstNUL(lexer.tokenCharacters(start..<end)), &facade)
            case .regularExpressionError(let code):
                facade.appendRegularExpressionErrorMessage(code)
            }
        }
    }

    private func appendErrorText(_ text: Swift.String, _ facade: inout JSC.JSParseFacade) {
        facade.appendErrorCharacters8(text.utf8.span)
    }

    /// The characters before the first NUL, where an error message ends a token.
    @_lifetime(copy characters)
    private func charactersBeforeFirstNUL(_ characters: Span<Unit>) -> Span<Unit> {
        var count = 0
        while count < characters.count && characters[count] != 0 {
            count += 1
        }
        return characters.extracting(first: count)
    }

    // MARK: Messages and predicates

    /// The token an unexpected-token error starts with.
    func unexpectedToken() -> UnexpectedToken {
        let kind: UnexpectedToken.Kind
        switch token.type {
        case .eof: kind = .endOfScript
        case .unterminatedIdentifierEscapeError, .unterminatedIdentifierUnicodeEscapeError: kind = .incompleteUnicodeEscape
        case .unterminatedMultilineCommentError: kind = .unterminatedMultilineComment
        case .unterminatedNumericLiteralError: kind = .unterminatedNumericLiteral
        case .unterminatedStringLiteralError: kind = .unterminatedStringLiteral
        case .invalidIdentifierEscapeError: kind = .invalidEscape
        case .escapedKeyword: kind = .escapedKeyword
        case .invalidIdentifierUnicodeEscapeError: kind = .invalidUnicodeEscape
        case .invalidNumericLiteralError: kind = .invalidNumericLiteral
        case .unterminatedOctalNumberError: kind = .octal
        case .invalidStringLiteralError: kind = .invalidStringLiteral
        case .invalidUnicodeEncodingError: kind = .invalidUnicodeEncoding
        case .invalidIdentifierUnicodeError: kind = .invalidUnicodeCodePoint
        case .error: kind = .unrecognized
        case .string: kind = .string
        case .integer, .double: kind = .number
        case .reservedIfStrict: kind = .reservedIfStrict
        case .reserved: kind = .reserved
        case .invalidPrivateNameError: kind = .invalidPrivateName
        case .privateName: kind = .privateName
        case .awaitKeyword, .identifier: kind = .identifier
        default: kind = token.type.isKeyword ? .keyword : .token
        }
        return UnexpectedToken(start: token.startPosition.offset, end: token.endPosition.offset, kind: kind)
    }

    /// Logs the failure and returns true when `token` cannot be used as a `kind`.
    mutating func failDueToKeyword(_ token: Token, _ kind: Swift.String, _ facade: inout JSC.JSParseFacade) -> Bool {
        let text = ErrorMessagePart.source(start: Int(token.startPosition.offset), end: Int(token.endPosition.offset))
        if strictMode && token.type == .reservedIfStrict {
            logSemanticError(ErrorMessage(.text("Cannot use the reserved word '"), text, .text("' as a \(kind) in strict mode")))
            return true
        }
        if token.type == .reserved || token.type == .reservedIfStrict {
            logSemanticError(ErrorMessage(.text("Cannot use the reserved word '"), text, .text("' as a \(kind)")))
            return true
        }
        if token.type.isKeyword {
            if !token.type.isContextualKeyword {
                logSemanticError(ErrorMessage(.text("Cannot use the keyword '"), text, .text("' as a \(kind)")))
                return true
            }
            if token.type == .letKeyword && strictMode {
                logSemanticError(.text("Cannot use 'let' as a \(kind) \(disallowedIdentifierLetReason())"))
                return true
            }
            if token.type == .awaitKeyword && !canUseIdentifierAwait {
                logSemanticError(.text("Cannot use 'await' as a \(kind) \(disallowedIdentifierAwaitReason())"))
                return true
            }
            if token.type == .yieldKeyword && !canUseIdentifierYield {
                logSemanticError(.text("Cannot use 'yield' as a \(kind) \(disallowedIdentifierYieldReason())"))
                return true
            }
        }
        return false
    }

    /// Consumes type, or records the message with the token and returns false.
    mutating func consumeOrFail(_ type: JSC.JSTokenType, _ message: ErrorMessage, _ facade: inout JSC.JSParseFacade) -> Bool {
        if consume(type, [], &facade) {
            return true
        }
        logTokenError(message)
        return false
    }

    /// Consumes type, or records "Expected '<tokenString>' to <operation> <production>" and returns false.
    mutating func handleProductionOrFail(
        _ type: JSC.JSTokenType,
        _ tokenString: Swift.String,
        _ operation: Swift.String,
        _ production: Swift.String,
        _ facade: inout JSC.JSParseFacade
    ) -> Bool {
        if consume(type, [], &facade) {
            return true
        }
        logProductionError(tokenString, operation, production)
        return false
    }

    // Out of line, so a production that is there builds no message (the interpolation allocates).
    @inline(never)
    private mutating func logProductionError(_ tokenString: Swift.String, _ operation: Swift.String, _ production: Swift.String) {
        logTokenError(ErrorMessage.text("Expected '\(tokenString)' to \(operation) \(production)"))
    }
}

extension ErrorMessage {
    /// Out of line, as the multi-part ErrorMessage initialisers.
    @inline(never)
    static func text(_ string: Swift.String) -> ErrorMessage { ErrorMessage([.text(string)]) }
}
