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

import Foundation
@_spi(SQLite) internal import WebCore
import WebKit_Internal
import wtf

// A migration path, not the current schema: a database opened at version N runs the statements from N onwards, so a
// schema change appends an array rather than editing an earlier one.
private let schemaV1Statements: [SQLText] = [
    "CREATE TABLE sites (domain TEXT PRIMARY KEY NOT NULL, signals INT NOT NULL, last_updated REAL NOT NULL)",
    "CREATE TABLE metadata (key TEXT PRIMARY KEY NOT NULL, value INT NOT NULL)",
]
private let schemaStatements: [[SQLText]] = [schemaV1Statements]
private let currentSchemaVersion = Int32(schemaStatements.count)

private let databaseFileName = "IsolatedSites.db"
private let didImportUserInteractionsKey = "didImportUserInteractions"

// SQLITE_CORRUPT and SQLITE_NOTADB: the only errors worth starting over for.
private let sqliteCorrupt: Int32 = 11
private let sqliteNotADatabase: Int32 = 26

private enum Statement: UInt32, SQLiteStatementKey {
    case insertSite
    case deleteSite

    var sql: SQLText {
        switch self {
        case .insertSite: "INSERT OR REPLACE INTO sites (domain, signals, last_updated) VALUES (?, ?, ?)"
        case .deleteSite: "DELETE FROM sites WHERE domain = ?"
        }
    }
}

private enum OpenResult {
    case success
    case retain
    case discard
}

// A row of the sites table as it is stored.
struct IsolatedSiteRecord: Sendable {
    var domain: Swift.String
    var signals: UInt64
    var lastUpdated: Double
}

// What RegistrableDomain stores for a domain: the C++ persistence takes a RegistrableDomain and binds its string(),
// and an empty domain is constructed as "nullOrigin" (RegistrableDomain.h:103).
private let nullOriginName = "nullOrigin"

private func storedName(_ domain: Swift.String) -> Swift.String {
    domain.isEmpty ? nullOriginName : domain
}

private func logError(_ method: Swift.String, _ action: Swift.String, _ database: SQLiteDatabase) {
    WebKit.LogChannel.SiteIsolation().releaseLog
        .error(
            "IsolatedSitePersistence::\(method, privacy: .public): Failed to \(action, privacy: .public) (\(database.lastErrorCode)) - \(database.lastErrorMessage, privacy: .public)"
        )
}

private func logClosed(_ method: Swift.String) {
    WebKit.LogChannel.SiteIsolation().releaseLog
        .error("IsolatedSitePersistence::\(method, privacy: .public): Attempted operation on closed database.")
}

// The isolated sites, in <directory>/IsolatedSites.db. It is made on the store's work queue and every call arrives
// there, through the Mutex of IsolatedSiteState's slot.
final class IsolatedSitePersistence {
    private var database = SQLiteDatabase()

    init(directoryPath: Swift.String) {
        _ = openDatabase(directoryPath)
    }

    deinit {
        if database.isOpen {
            closeDatabase()
        }
    }

    private var isDatabaseOpen: Bool { database.isOpen }

    func allSites() -> [IsolatedSiteRecord] {
        guard isDatabaseOpen else {
            logClosed("allSites")
            return []
        }
        var statement: SQLiteStatement
        do throws(SQLiteError) {
            statement = try database.prepare("SELECT domain, signals, last_updated FROM sites")
        } catch {
            logError("allSites", "prepare select all sites statement", database)
            return []
        }
        // The C++ answered a HashMap<RegistrableDomain, SiteRecord> filled with `set`: rows whose domains differ only in
        // ASCII case are one entry, which keeps the first row's spelling and takes the last row's value. The entries stay
        // in the order of their first row, which is the order the C++ map was filled in.
        var sites: [IsolatedSiteRecord] = []
        var indexByKey: [[UInt16]: Int] = [:]
        // A step error ends the loop, as the C++ loop ended; the rows before it stay.
        try? statement.forEachRow { row throws(SQLiteError) in
            let domain = row.text(0).description
            // RegistrableDomain::isEmpty() is true for "nullOrigin" too, which is what an empty domain is stored as.
            if domain.isEmpty || domain == nullOriginName {
                return
            }
            let signals = UInt64(bitPattern: row.int64(1))
            let lastUpdated = row.double(2)
            let key = domainFoldedKey(domain)
            if let index = indexByKey[key] {
                sites[index].signals = signals
                sites[index].lastUpdated = lastUpdated
            } else {
                indexByKey[key] = sites.count
                sites.append(IsolatedSiteRecord(domain: domain, signals: signals, lastUpdated: lastUpdated))
            }
        }
        return sites
    }

    func setRecordForSite(_ domain: Swift.String, signals: UInt64, lastUpdated: Double) {
        guard isDatabaseOpen else {
            logClosed("setRecordForSite")
            return
        }
        do throws(SQLiteError) {
            var insert = try database.statement(Statement.insertSite)
            try insert.bind(storedName(domain), at: 1)
            try insert.bind(Int64(bitPattern: signals), at: 2)
            try insert.bind(lastUpdated, at: 3)
            try insert.execute()
        } catch {
            logError("setRecordForSite", "insert or replace site", database)
        }
    }

    func deleteAllSites() {
        guard isDatabaseOpen else {
            logClosed("deleteAllSites")
            return
        }
        do throws(SQLiteError) {
            var statement = try database.prepare("DELETE FROM sites")
            try statement.execute()
        } catch {
            logError("deleteAllSites", "delete all sites", database)
        }
    }

    func deleteSitesUpdatedSince(_ cutoff: Double) {
        guard isDatabaseOpen else {
            logClosed("deleteSitesUpdatedSince")
            return
        }
        do throws(SQLiteError) {
            var statement = try database.prepare("DELETE FROM sites WHERE last_updated >= ?")
            try statement.bind(cutoff, at: 1)
            try statement.execute()
        } catch {
            logError("deleteSitesUpdatedSince", "delete sites updated since a cutoff", database)
        }
    }

    func deleteSites(_ domains: [Swift.String]) {
        guard isDatabaseOpen else {
            logClosed("deleteSites")
            return
        }
        for domain in domains {
            do throws(SQLiteError) {
                var statement = try database.statement(Statement.deleteSite)
                try statement.bind(storedName(domain), at: 1)
                try statement.execute()
            } catch {
                logError("deleteSites", "delete site", database)
            }
        }
    }

    func didImportUserInteractions() -> Bool {
        guard isDatabaseOpen else {
            return false
        }
        do throws(SQLiteError) {
            var statement = try database.prepare("SELECT value FROM metadata WHERE key = ?")
            try statement.bind(didImportUserInteractionsKey, at: 1)
            // A step error answers false, as the C++ `step() == SQLITE_ROW && ...` did.
            guard let value = try? statement.firstRow({ $0.int32(0) }) else {
                return false
            }
            return value != 0
        } catch {
            logError("didImportUserInteractions", "query metadata", database)
            return false
        }
    }

    func setDidImportUserInteractions() {
        guard isDatabaseOpen else {
            logClosed("setDidImportUserInteractions")
            return
        }
        do throws(SQLiteError) {
            var statement = try database.prepare("INSERT OR REPLACE INTO metadata (key, value) VALUES (?, ?)")
            try statement.bind(didImportUserInteractionsKey, at: 1)
            try statement.bind(Int32(1), at: 2)
            try statement.execute()
        } catch {
            logError("setDidImportUserInteractions", "set metadata", database)
        }
    }

    // Only a file we cannot interpret is worth starting over for; discarding credential evidence over a full disk or
    // a locked volume would be far worse than not persisting this run.
    private func reportAndClassify(_ method: Swift.String, _ action: Swift.String) -> OpenResult {
        logError(method, action, database)
        let error = database.lastErrorCode
        if error == sqliteCorrupt || error == sqliteNotADatabase {
            return .discard
        }
        return .retain
    }

    private func openDatabase(_ directoryPath: Swift.String) -> OpenResult {
        assert(!directoryPath.isEmpty)
        // Its result is ignored; the open below reports any failure.
        _ = FileSystem.makeAllDirectories(WTF.String(directoryPath))

        let path = pathByAppendingComponents(directoryPath, databaseFileName)
        let result = openDatabase(atPath: path)
        if result != .discard {
            return result
        }

        closeDatabase()

        // Deletes the file, -shm and -wal, in that order.
        if !WebCore.SQLiteFileSystem.deleteDatabaseFile(WTF.String(path)) {
            WebKit.LogChannel.SiteIsolation().releaseLog
                .error(
                    "IsolatedSitePersistence::openDatabase: Failed to delete unusable database; site isolation signals will not persist."
                )
            return .retain
        }

        WebKit.LogChannel.SiteIsolation().releaseLog
            .log("IsolatedSitePersistence::openDatabase: Deleted unusable database and recreating it from scratch.")
        return openDatabase(atPath: path)
    }

    private func openDatabase(atPath path: Swift.String) -> OpenResult {
        database = SQLiteDatabase()

        do throws(SQLiteError) {
            try database.open(path: path, mode: .readWriteCreate, options: [.canSuspendWhileLocked])
        } catch {
            return reportAndClassify("openDatabaseAtPath", "open database")
        }

        var version: Int32 = 0
        do throws(SQLiteError) {
            var statement = try database.prepare("PRAGMA user_version")
            guard let current = try statement.firstRow({ $0.int32(0) }) else {
                return reportAndClassify("openDatabaseAtPath", "read schema version")
            }
            version = current
        } catch {
            return reportAndClassify("openDatabaseAtPath", "read schema version")
        }

        if version < 0 || version > currentSchemaVersion {
            WebKit.LogChannel.SiteIsolation().releaseLog
                .error(
                    "IsolatedSitePersistence::openDatabaseAtPath: Found unexpected schema version \(version) (expected at most \(currentSchemaVersion))."
                )
            return .discard
        }

        if version < currentSchemaVersion {
            // A transaction that is not committed rolls back when it goes out of scope, as SQLiteTransaction did.
            let transaction = try? database.beginTransaction()
            for index in Int(version)..<Int(currentSchemaVersion) {
                for statement in schemaStatements[index] {
                    do throws(SQLiteError) {
                        try database.execute(statement)
                    } catch {
                        return reportAndClassify("openDatabaseAtPath", "execute schema statement")
                    }
                }
            }
            do throws(SQLiteError) {
                try database.execute("PRAGMA user_version = \(currentSchemaVersion)")
            } catch {
                return reportAndClassify("openDatabaseAtPath", "set schema version")
            }
            // The C++ ignored the commit's result.
            try? transaction?.commit()
        }

        // The C++ kept both statements prepared; the cached ones are prepared here once to report a failure at open.
        do throws(SQLiteError) {
            _ = try database.statement(Statement.insertSite)
        } catch {
            return reportAndClassify("openDatabaseAtPath", "prepare insert statement")
        }
        do throws(SQLiteError) {
            _ = try database.statement(Statement.deleteSite)
        } catch {
            return reportAndClassify("openDatabaseAtPath", "prepare delete statement")
        }

        turnOnIncrementalAutoVacuum()
        return .success
    }

    // SQLiteDatabase::turnOnIncrementalAutoVacuum, whose result the C++ ignored: the mode is 0 (none), 1 (full) or 2
    // (incremental); a database that had none is vacuumed so that the new mode takes effect.
    private func turnOnIncrementalAutoVacuum() {
        let mode: Int32
        do throws(SQLiteError) {
            var statement = try database.prepare("PRAGMA auto_vacuum")
            guard let current = try statement.firstRow({ $0.int32(0) }) else {
                return
            }
            mode = current
        } catch {
            return
        }
        switch mode {
        case 2:
            break
        case 1:
            try? database.execute("PRAGMA auto_vacuum = 2")
        default:
            if (try? database.execute("PRAGMA auto_vacuum = 2")) != nil {
                try? database.execute("VACUUM")
            }
        }
    }

    private func closeDatabase() {
        if database.isOpen {
            try? database.close()
        }
    }
}
