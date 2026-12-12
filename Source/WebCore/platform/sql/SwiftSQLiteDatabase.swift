//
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

// The typed Swift API over WebCore::SQLiteConnection, which checks every call.

#if canImport(SQLite3)
internal import SQLite3
#else
internal import WebCore_Private.Core.SQLiteDatabase // Its <sqlite3.h> gives the SQLITE_ codes, off Apple not a module of its own.
#endif
public import WebCore_Private.Core.SQLiteConnection
public import wtf

// MARK: - Errors

/// A failed SQLite call, with its extended result code and message.
@_spi(SQLite)
@_expose(!Cxx)
@frozen
public struct SQLiteError: Error {
    /// SQLite's extended result code.
    public let extendedCode: Int32
    /// The connection's last error message, or the description of the code when the call has no connection.
    public let message: Swift.String

    /// The primary result code, without the extended bits.
    public var code: Int32 { extendedCode & 0xff }
    /// Whether the code is SQLITE_CORRUPT or SQLITE_NOTADB.
    public var isCorruption: Bool { code == SQLITE_CORRUPT || code == SQLITE_NOTADB }
    /// Whether the code is SQLITE_CONSTRAINT.
    public var isConstraint: Bool { code == SQLITE_CONSTRAINT }
    /// Whether the code is SQLITE_FULL.
    public var isFull: Bool { code == SQLITE_FULL }
    /// Whether the code is SQLITE_BUSY.
    public var isBusy: Bool { code == SQLITE_BUSY }
    /// Whether the code is SQLITE_INTERRUPT.
    public var isInterrupted: Bool { code == SQLITE_INTERRUPT }
    /// Whether the code is SQLITE_CANTOPEN.
    public var isCantOpen: Bool { code == SQLITE_CANTOPEN }
    /// SQLite's description of the primary code.
    public var errorString: Swift.String { sqliteSwiftString(WebCore.SQLiteConnection.errorString(code)) }

    @usableFromInline
    init(_ result: Int32, _ connection: WebCore.SQLiteConnection) {
        extendedCode = result
        message = sqliteSwiftString(connection.lastErrorMessage())
    }

    init(_ result: Int32) {
        extendedCode = result
        message = sqliteSwiftString(WebCore.SQLiteConnection.errorString(result & 0xff))
    }

    // A refusal that left no SQLite error, such as one on a closed database, reports SQLITE_MISUSE.
    @usableFromInline
    init(refusedBy connection: WebCore.SQLiteConnection) {
        let lastError = connection.lastError()
        let refused = lastError == SQLITE_OK || lastError == SQLITE_ROW || lastError == SQLITE_DONE
        self.init(refused ? SQLITE_MISUSE : lastError, connection)
    }

    // SQLITE_OK, SQLITE_ROW and SQLITE_DONE, which an inlinable body cannot name; SQLiteConnection.cpp asserts them.
    @inlinable
    static var ok: Int32 { 0 }
    @inlinable
    static var row: Int32 { 100 }
    @inlinable
    static var done: Int32 { 101 }

    @inlinable
    static func check(_ result: Int32, _ connection: WebCore.SQLiteConnection) throws(SQLiteError) {
        if result != ok {
            throw SQLiteError(result, connection)
        }
    }
}

// MARK: - SQL text

/// SQL text built only from string literals, numbers and placeholders.
@_spi(SQLite)
@_expose(!Cxx)
@frozen
public struct SQLText: ExpressibleByStringInterpolation, CustomStringConvertible {
    @usableFromInline
    let text: Swift.String

    /// The SQL as a String, for logging.
    public var description: Swift.String { text }

    /// SQL text that is the literal.
    public init(stringLiteral literal: StaticString) {
        text = literal.description
    }

    /// SQL text that is the interpolated literal.
    public init(stringInterpolation: StringInterpolation) {
        text = stringInterpolation.text
    }

    /// Collects a literal's fragments, and the SQL text, numbers and placeholders interpolated into it.
    public struct StringInterpolation: StringInterpolationProtocol {
        fileprivate var text = ""

        /// An empty text with room for the literal.
        public init(literalCapacity: Int, interpolationCount: Int) {
            text.reserveCapacity(literalCapacity)
        }

        /// Appends a fragment of the literal.
        public mutating func appendLiteral(_ literal: StaticString) {
            text += literal.description
        }

        /// Appends other SQL text.
        public mutating func appendInterpolation(_ fragment: SQLText) {
            text += fragment.text
        }

        /// Appends a number.
        public mutating func appendInterpolation(_ value: Int32) {
            text += Swift.String(value)
        }

        /// Appends the integers, separated by commas.
        public mutating func appendInterpolation(integers values: some Sequence<UInt32>) {
            text += values.map { Swift.String($0) }.joined(separator: ", ")
        }

        /// Appends the numbers, separated by commas.
        public mutating func appendInterpolation(numbers values: some Sequence<Double>) {
            text += values.map { sqliteSwiftString(WTF.String.number($0)) }.joined(separator: ", ")
        }

        /// Appends that many placeholders, separated by commas, and none for a count below one.
        public mutating func appendInterpolation(placeholders count: Int) {
            text += repeatElement("?", count: max(count, 0)).joined(separator: ", ")
        }
    }
}

/// A cached statement: one per case of a conforming type, per connection, for raw values below 1,024.
@_spi(SQLite)
public protocol SQLiteStatementKey: RawRepresentable where RawValue == UInt32 {
    /// The statement's SQL.
    var sql: SQLText { get }
}

// MARK: - Database

/// A database on a connection that checks every call, and which Swift and C++ may both use.
@_spi(SQLite)
@_expose(!Cxx)
@frozen
public struct SQLiteDatabase {
    /// Whether open may write to the file, and create it when it is missing.
    public enum OpenMode {
        case readOnly
        case readWrite
        case readWriteCreate
    }

    /// What open asks of the file's protection and of suspension.
    public struct OpenOptions: OptionSet, Sendable {
        /// The options as bits.
        public let rawValue: UInt8

        /// The options with these bits.
        public init(rawValue: UInt8) {
            self.rawValue = rawValue
        }

        /// The process may suspend while the database holds a lock.
        public static let canSuspendWhileLocked = OpenOptions(rawValue: 1 << 0)
        /// The file's protection is complete until the first user authentication.
        public static let fileProtectionCompleteUntilFirstUserAuthentication = OpenOptions(rawValue: 1 << 1)
    }

    @usableFromInline
    let connection: WebCore.SQLiteConnection

    /// A database on a new connection.
    public init() {
        connection = WebCore.SQLiteConnection.create().get()
    }

    /// A database over a connection that C++ owns too.
    @inlinable
    public init(_ connection: WebCore.SQLiteConnection) {
        self.connection = connection
    }

    /// Opens the database at the path, after closing the one that is open.
    public func open(path: Swift.String, mode: OpenMode = .readWriteCreate, options: OpenOptions = []) throws(SQLiteError) {
        let connectionMode: WebCore.SQLiteConnectionOpenMode
        switch mode {
        case .readOnly:
            connectionMode = .ReadOnly
        case .readWrite:
            connectionMode = .ReadWrite
        case .readWriteCreate:
            connectionMode = .ReadWriteCreate
        }
        let result = connection.open(
            sqliteWTFString(path),
            connectionMode,
            options.contains(.canSuspendWhileLocked) ? .Yes : .No,
            options.contains(.fileProtectionCompleteUntilFirstUserAuthentication) ? .Yes : .No
        )
        try SQLiteError.check(result, connection)
    }

    /// Opens a database that lives in memory only.
    public func openInMemory() throws(SQLiteError) {
        try open(path: ":memory:")
    }

    /// Closes the database; fails with SQLITE_BUSY while a statement is alive.
    public func close() throws(SQLiteError) {
        try SQLiteError.check(connection.close(), connection)
    }

    /// Whether a database is open.
    @inlinable
    public var isOpen: Bool { connection.isOpen() }

    /// Interrupts the call that is running, which fails with SQLITE_INTERRUPT.
    public func interrupt() {
        connection.interrupt()
    }

    // MARK: Statements

    /// Runs the SQL, which fails unless the statement finishes with SQLITE_DONE.
    public func execute(_ sql: SQLText) throws(SQLiteError) {
        let result = connection.execute(sqliteWTFString(sql.text))
        if result != SQLITE_DONE {
            throw SQLiteError(result, connection)
        }
    }

    /// Prepares the SQL as a statement.
    public func prepare(_ sql: SQLText) throws(SQLiteError) -> SQLiteStatement {
        let handle = connection.prepare(sqliteWTFString(sql.text))
        if handle.generation == 0 {
            throw SQLiteError(refusedBy: connection)
        }
        return SQLiteStatement(connection, handle)
    }

    /// The key's cached statement, which is prepared the first time; traps if it is already in use.
    @inlinable
    public func statement<Key: SQLiteStatementKey>(_ key: Key) throws(SQLiteError) -> SQLiteStatement {
        let keyTypeID = UInt64(UInt(bitPattern: ObjectIdentifier(Key.self)))
        var handle = connection.borrowCached(keyTypeID, key.rawValue)
        if handle.generation == 0 {
            handle = connection.prepareCached(keyTypeID, key.rawValue, sqliteWTFString(key.sql.text))
        }
        if handle.generation == 0 {
            throw SQLiteError(refusedBy: connection)
        }
        return SQLiteStatement(connection, handle)
    }

    // MARK: Schema and maintenance

    /// The database's user_version, or 0 when it cannot be read.
    public var userVersion: Int32 {
        firstValue("PRAGMA user_version") { $0.int32(0) } ?? 0
    }

    /// Sets the database's user_version.
    public func setUserVersion(_ version: Int32) throws(SQLiteError) {
        try execute("PRAGMA user_version = \(version)")
    }

    /// The SQL that created the table, or an empty string when the database has no such table.
    public func tableSQL(_ name: Swift.String) -> Swift.String {
        firstValue("SELECT sql FROM sqlite_master WHERE type = 'table' AND name = ?;", binding: name) { sqliteSwiftString($0.text(0)) }
            ?? ""
    }

    /// Whether the database has a table of that name.
    public func tableExists(_ name: Swift.String) -> Bool {
        !tableSQL(name).isEmpty
    }

    /// The names of the table's columns, or none when they cannot be read.
    public func columns(of table: Swift.String) -> [Swift.String] {
        var names: [Swift.String] = []
        do {
            var statement = try prepare("SELECT name FROM pragma_table_info(?)")
            try statement.bind(table, at: 1)
            try statement.forEachRow { row in
                names.append(sqliteSwiftString(row.text(0)))
            }
        } catch {
            return []
        }
        return names
    }

    /// Frees the pages that incremental vacuum can free.
    public func incrementalVacuum() throws(SQLiteError) {
        var statement = try prepare("PRAGMA incremental_vacuum")
        while try statement.step() {}
    }

    /// Drops every table that SQLite does not own.
    public func clearAllTables() {
        connection.clearAllTables()
    }

    /// The number of rows the last insert, update or delete changed.
    public var changes: Int32 { connection.changes() }

    /// Whether a transaction is open.
    public var transactionInProgress: Bool { connection.transactionInProgress() }

    /// SQLite's result for the connection's most recent call.
    public var lastErrorCode: Int32 { connection.lastError() }

    /// SQLite's message for the connection's most recent error.
    public var lastErrorMessage: Swift.String { sqliteSwiftString(connection.lastErrorMessage()) }

    /// Gives back the memory SQLite can free.
    public func releaseMemory() {
        connection.releaseMemory()
    }

    private func firstValue<Value>(_ sql: SQLText, binding text: Swift.String? = nil, _ read: (borrowing SQLiteRow) -> Value) -> Value? {
        do {
            var statement = try prepare(sql)
            if let text {
                try statement.bind(text, at: 1)
            }
            return try statement.firstRow(read)
        } catch {
            return nil
        }
    }
}

@available(*, unavailable)
extension SQLiteDatabase: Sendable {}

// MARK: - Strings

@usableFromInline
func sqliteWTFString(_ string: Swift.String) -> WTF.String {
    if string.isEmpty {
        return WTF.String()
    }
    if string.utf8.allSatisfy({ $0 < 0x80 }) {
        return WTF.String(WTF.latin1CharactersOfBytes(string.utf8Span.span))
    }
    return WTF.String(Array(string.utf16).span)
}

func sqliteSwiftString(_ string: borrowing WTF.String) -> Swift.String {
    if string.is8Bit() {
        let characters: Span<WTF.Latin1Character> = string.span8()
        if !characters.isEmpty {
            // Only ASCII is the same in Latin-1 and UTF-8.
            let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(characters)
            if var text = try? UTF8Span(validating: bytes), text.checkForASCII() {
                return Swift.String(copying: text)
            }
        }
        var scalars = Swift.String.UnicodeScalarView()
        for index in characters.indices {
            scalars.append(Unicode.Scalar(characters[index].value))
        }
        return Swift.String(scalars)
    }
    let units: Span<UInt16> = string.checkedSpan16()
    var array: [UInt16] = []
    array.reserveCapacity(units.count)
    for index in units.indices {
        array.append(units[index])
    }
    return Swift.String(decoding: array, as: Unicode.UTF16.self)
}
