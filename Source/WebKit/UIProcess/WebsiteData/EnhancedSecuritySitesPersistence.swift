// Copyright (C) 2025 Apple Inc. All rights reserved.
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

@_spi(SQLite) internal import WebCore
import WebKit_Internal
import wtf

private let databaseFileName = "EnhancedSecuritySites.db"

// Disabled sites last modified before this many seconds ago are deleted when the database opens.
private let enhancedSecuritySiteExpiryAge: Double = 90 * 24 * 3600

private enum Statement: UInt32, SQLiteStatementKey {
    case selectSite
    case insertSite
    case deleteSite

    var sql: SQLText {
        switch self {
        case .selectSite: "SELECT enhanced_security_state FROM sites WHERE site = ?"
        case .insertSite: "INSERT OR REPLACE INTO sites (site, enhanced_security_state, last_modified) VALUES (?, ?, ?)"
        case .deleteSite: "DELETE FROM sites WHERE site = ?"
        }
    }
}

// What RegistrableDomain stores for a domain: the C++ persistence takes a RegistrableDomain and binds its string(),
// and an empty domain is constructed as "nullOrigin" (RegistrableDomain.h:103).
private let nullOriginName = "nullOrigin"

private func storedName(_ domain: Swift.String) -> Swift.String {
    domain.isEmpty ? nullOriginName : domain
}

private func logError(_ method: Swift.String, _ action: Swift.String, _ database: SQLiteDatabase) {
    WebKit.LogChannel.EnhancedSecurity().releaseLog
        .error(
            "EnhancedSecuritySitesPersistence::\(method, privacy: .public): Failed to \(action, privacy: .public) (\(database.lastErrorCode)) - \(database.lastErrorMessage, privacy: .public)"
        )
}

private func logClosed(_ method: Swift.String) {
    WebKit.LogChannel.EnhancedSecurity().releaseLog
        .error("\(method, privacy: .public): Attempted operation on closed database.")
}

// The sites with enhanced security, in <directory>/EnhancedSecuritySites.db. Every call arrives on the holder's work
// queue.
final class EnhancedSecuritySitesPersistence {
    private let database = SQLiteDatabase()

    init(directoryPath: Swift.String) {
        openDatabase(directoryPath)
    }

    deinit {
        closeDatabase()
    }

    var isDatabaseOpen: Bool { database.isOpen }

    func deleteSites(_ sites: [Swift.String]) {
        guard isDatabaseOpen else {
            logClosed("deleteSites")
            return
        }
        for site in sites {
            deleteSite(site)
        }
    }

    func deleteAllSites() {
        guard isDatabaseOpen else {
            WebKit.LogChannel.EnhancedSecurity().releaseLog
                .error("deleteAllSites: Delete all attempted on closed database, trying file deletion instead.")
            return
        }
        do throws(SQLiteError) {
            try database.execute("DELETE FROM sites")
        } catch {
            logError("deleteAllSites", "delete all sites", database)
        }
    }

    func enhancedSecurityOnlyDomains() -> [Swift.String] {
        domains(
            matching: "SELECT site FROM sites WHERE enhanced_security_state != 0",
            "enhancedSecurityOnlyDomains",
            "fetch enhanced security only sites"
        )
    }

    func allEnhancedSecuritySites() -> [Swift.String] {
        domains(matching: "SELECT site FROM sites", "allEnhancedSecuritySites", "fetch all sites")
    }

    func trackEnhancedSecurityForDomain(_ site: Swift.String, _ reason: WebKit.EnhancedSecurity) {
        guard isDatabaseOpen else {
            logClosed("trackEnhancedSecurityForDomain")
            return
        }
        do throws(SQLiteError) {
            var select = try database.statement(Statement.selectSite)
            try select.bind(storedName(site), at: 1)
            let state = try select.firstRow { $0.int32(0) }
            // A site the user disabled stays disabled.
            if let state, state == Int32(WebKit.EnhancedSecurity.Disabled.rawValue) {
                return
            }
        } catch {
            logError("trackEnhancedSecurityForDomain", "query specific site", database)
            return
        }
        // The time is rounded down to the day.
        let secondsPerDay = 86400.0
        let now = (WTF.WallTime.now().secondsSinceEpoch().value() / secondsPerDay).rounded(.down) * secondsPerDay
        do throws(SQLiteError) {
            var insert = try database.statement(Statement.insertSite)
            try insert.bind(storedName(site), at: 1)
            try insert.bind(Int32(reason.rawValue), at: 2)
            try insert.bind(now, at: 3)
            try insert.execute()
        } catch {
            logError("trackEnhancedSecurityForDomain", "insert or replace site", database)
        }
    }

    private func deleteSite(_ site: Swift.String) {
        do throws(SQLiteError) {
            var statement = try database.statement(Statement.deleteSite)
            try statement.bind(storedName(site), at: 1)
            try statement.execute()
        } catch {
            logError("deleteSite", "delete site", database)
        }
    }

    private func domains(matching sql: SQLText, _ method: Swift.String, _ action: Swift.String) -> [Swift.String] {
        guard isDatabaseOpen else {
            logClosed(method)
            return []
        }
        var sites: [Swift.String] = []
        do throws(SQLiteError) {
            var statement = try database.prepare(sql)
            try statement.forEachRow { row throws(SQLiteError) in
                // The C++ rows go through RegistrableDomain::fromRawString, which makes an empty one "nullOrigin".
                sites.append(storedName(row.text(0).description))
            }
        } catch {
            logError(method, action, database)
            return []
        }
        return sites
    }

    private func openDatabase(_ directoryPath: Swift.String) {
        assert(!directoryPath.isEmpty)
        _ = FileSystem.makeAllDirectories(WTF.String(directoryPath))
        // As in WTF, an empty directory gives "/EnhancedSecuritySites.db", which fails to open.
        let path = pathByAppendingComponents(directoryPath, databaseFileName)
        do throws(SQLiteError) {
            try database.open(path: path, mode: .readWriteCreate, options: [.canSuspendWhileLocked])
        } catch {
            logError("openDatabase", "open database", database)
            closeDatabase()
            return
        }
        let log = WebKit.LogChannel.EnhancedSecurity().releaseLog
        do throws(SQLiteError) {
            if !database.tableExists("sites") {
                try database.execute(
                    "CREATE TABLE sites (site TEXT PRIMARY KEY NOT NULL, enhanced_security_state INT NOT NULL, last_modified REAL NOT NULL)"
                )
                log.log("EnhancedSecuritySitesPersistence::openDatabase: Table sites created")
            }
        } catch {
            logError("openDatabase", "create `sites` table", database)
            closeDatabase()
            return
        }
        do throws(SQLiteError) {
            if !indexExists("idx_sites_enhanced_security_state") {
                try database.execute("CREATE INDEX idx_sites_enhanced_security_state ON sites(enhanced_security_state)")
                log.log("EnhancedSecuritySitesPersistence::openDatabase: Index idx_sites_enhanced_security_state created")
            }
        } catch {
            logError("openDatabase", "create `enhanced_security_state` index on `sites` table", database)
            closeDatabase()
            return
        }
        do throws(SQLiteError) {
            if !database.columns(of: "sites").contains("last_modified") {
                try database.execute("ALTER TABLE sites ADD COLUMN last_modified REAL NOT NULL DEFAULT 0")
                log.log("EnhancedSecuritySitesPersistence::openDatabase: Added last_modified column to sites table")
            }
        } catch {
            logError("openDatabase", "add last_modified column", database)
            closeDatabase()
            return
        }
        do throws(SQLiteError) {
            var expiry = try database.prepare("DELETE FROM sites WHERE enhanced_security_state = 0 AND last_modified < ?")
            try expiry.bind(WTF.WallTime.now().secondsSinceEpoch().value() - enhancedSecuritySiteExpiryAge, at: 1)
            try expiry.execute()
            log.log("EnhancedSecuritySitesPersistence::openDatabase: Deleted stale disabled sites older than 90 days")
        } catch {
            log.log("EnhancedSecuritySitesPersistence::openDatabase: Failed to delete stale disabled sites")
        }
        // The C++ kept the three statements prepared, in this order, and a failure to prepare one closed the database
        // (reportErrorAndCloseDatabase); the cached ones are prepared here once to report and close at open.
        do throws(SQLiteError) {
            _ = try database.statement(Statement.insertSite)
        } catch {
            logError("openDatabase", "prepare insert statement", database)
            closeDatabase()
            return
        }
        do throws(SQLiteError) {
            _ = try database.statement(Statement.selectSite)
        } catch {
            logError("openDatabase", "prepare select specific site statement", database)
            closeDatabase()
            return
        }
        do throws(SQLiteError) {
            _ = try database.statement(Statement.deleteSite)
        } catch {
            logError("openDatabase", "prepare delete statement", database)
            closeDatabase()
            return
        }
        turnOnIncrementalAutoVacuum()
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

    private func indexExists(_ name: Swift.String) -> Bool {
        guard var statement = try? database.prepare("SELECT sql FROM sqlite_master WHERE type = 'index' AND name = ?"),
            (try? statement.bind(name, at: 1)) != nil
        else {
            return false
        }
        return ((try? statement.firstRow { _ in true }) ?? nil) ?? false
    }

    private func closeDatabase() {
        if database.isOpen {
            WebKit.LogChannel.EnhancedSecurity().releaseLog.log("EnhancedSecuritySitesPersistence::closeDatabase: Closing database")
            try? database.close()
        }
    }
}
