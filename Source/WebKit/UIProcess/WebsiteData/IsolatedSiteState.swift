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

import Dispatch
import Foundation
import Synchronization
@_spi(SQLite) internal import WebCore
import WebKit_Internal
import wtf
internal import wtf.Core.cocoa.MainThreadBlocks

// The one serial queue every store's persistence runs on, so that creating and deleting the database file of one
// directory do not race (IsolatedSiteStore::sharedWorkQueueSingleton).
private let workQueue = DispatchQueue(label: "IsolatedSiteStore Work Queue")

// What IsolatedSiteStore::Signal's raw values are, and the sets the C++ built from them.
private enum Signal: UInt8 {
    case autofill = 1
    case firstPartyVisit = 2
    case firstPartyUserGesture = 4
    case highValueFraudTarget = 8
}

private let persistedSignals: UInt8 = Signal.autofill.rawValue | Signal.firstPartyVisit.rawValue | Signal.firstPartyUserGesture.rawValue
private let firstPartySignals: UInt8 = Signal.firstPartyVisit.rawValue | Signal.firstPartyUserGesture.rawValue
private let defaultMaximumSiteCount: UInt32 = 5000

// Ordered as the C++ EvictionTier: the first to go is the lowest.
private enum EvictionTier: UInt8 {
    case visitOnly
    case gestured
    case credentialEvidence
}

private struct SiteEntry {
    var lastUpdated: Double = 0
    var signals: UInt8 = 0
}

// The key RegistrableDomain's hash and equality see: the UTF-16 units with ASCII case folded (RegistrableDomain.h:82-90;
// equalIgnoringASCIICase), an empty name being "nullOrigin" (RegistrableDomain.h:103). A Swift String key would instead
// compare by Unicode canonical equivalence and be case-sensitive.
func domainFoldedKey(_ name: Swift.String) -> [UInt16] {
    let units = name.isEmpty ? Array("nullOrigin".utf16) : Array(name.utf16)
    return units.map { (0x41...0x5A).contains($0) ? $0 + 0x20 : $0 }
}

// A map keyed as the C++ HashMap<RegistrableDomain, ...> was: names that differ only in ASCII case are one key, and
// the key keeps the spelling of its first insert (a later set replaces the value only).
private struct DomainMap<Value> {
    private var storage: [[UInt16]: (name: Swift.String, value: Value)] = [:]

    var count: Int { storage.count }

    var all: [(name: Swift.String, value: Value)] { Array(storage.values) }

    subscript(domain: Swift.String) -> Value? {
        get { storage[domainFoldedKey(domain)]?.value }
        set {
            let key = domainFoldedKey(domain)
            guard let newValue else {
                storage[key] = nil
                return
            }
            if let existing = storage[key] {
                storage[key] = (existing.name, newValue)
            } else {
                storage[key] = (domain, newValue)
            }
        }
    }

    mutating func removeAll() {
        storage.removeAll()
    }

    mutating func removeAll(where shouldRemove: (Value) -> Bool) {
        storage = storage.filter { !shouldRemove($0.value.value) }
    }
}

// The sites with the order the C++ HashMap<RegistrableDomain, Entry> iterated them in, which allDomains answers in and
// the eviction candidates are numbered in. The order comes from a WTF HashSet of the same domains that gets the same
// adds, removes, removeIf and clear as the map did; Swift's Dictionary order differs from run to run.
private struct OrderedSites {
    private var entries = DomainMap<SiteEntry>()
    private var order = WebKit.RegistrableDomainHashSet()

    private static func domain(_ name: Swift.String) -> WebCore.RegistrableDomain {
        WebCore.RegistrableDomain.fromRawString(consuming: WTF.String(name))
    }

    mutating func domains() -> WebKit.RegistrableDomainVector { WebKit.registrableDomainVector(&order) }

    mutating func inOrder() -> [(domain: Swift.String, entry: SiteEntry)] {
        var result: [(domain: Swift.String, entry: SiteEntry)] = []
        let ordered = domains()
        for index in 0..<ordered.size() {
            let name = WebKit.registrableDomainString(ordered[index]).description
            if let entry = entries[name] {
                result.append((name, entry))
            }
        }
        return result
    }

    var count: Int { entries.count }

    subscript(domain: Swift.String) -> SiteEntry? {
        get { entries[domain] }
        set {
            guard let newValue else {
                removeValue(forKey: domain)
                return
            }
            if entries[domain] == nil {
                WebKit.addRegistrableDomain(&order, Self.domain(domain))
            }
            entries[domain] = newValue
        }
    }

    mutating func removeValue(forKey domain: Swift.String) {
        if entries[domain] != nil {
            entries[domain] = nil
            _ = order.remove(Self.domain(domain))
        }
    }

    mutating func removeAll() {
        entries.removeAll()
        order = WebKit.RegistrableDomainHashSet()
    }

    mutating func removeAll(where shouldRemove: (SiteEntry) -> Bool) {
        var removed = WebKit.RegistrableDomainHashSet()
        let all = entries.all
        for (name, entry) in all where shouldRemove(entry) {
            WebKit.addRegistrableDomain(&removed, Self.domain(name))
        }
        entries.removeAll(where: shouldRemove)
        WebKit.removeRegistrableDomains(&order, removed)
    }
}

// What waits for the load: the C++ lambdas of allDomains and the three removals, as data. Each holds the id of its
// completion handler, which waits in the VoidHandlerBoxes or RegistrableDomainVectorHandlerBoxes of
// WebsiteDataHandlerHolder.swift, under the key of its store's token.
private enum LoadWaiter {
    case allDomains(UInt64)
    case removeAll(UInt64, hold: UInt64)
    case removeUpdatedSince(Double, UInt64, hold: UInt64)
    case removeSites([Swift.String], UInt64, hold: UInt64)
}

// The key the facade finds its store by, for the fetch (the C++ numbered the stores in its constructor). It is also the
// owner key of the boxes a store's entries park (WebsiteDataHandlerHolder.swift), and the enhanced-security holder takes
// its owner key from the same counter, so that no two owners of one box type share a key.
private let lastToken = Atomic<UInt64>(0)

func makeToken() -> UInt64 {
    lastToken.add(1, ordering: .relaxed).newValue
}

// The persistence, which is made on the work queue and used there. The Mutex makes the access a checked one: the
// persistence (not Sendable) is reached only inside withLock. It is destroyed on the work queue, to which the model's
// deinit hands the slot.
private final class PersistenceSlot: Sendable {
    let persistence = Mutex<IsolatedSitePersistence?>(nil)
}

// WallTime's round-down to a day: 0 for a time that is not finite or not positive.
private func roundDownToDay(_ seconds: Double) -> Double {
    let secondsPerDay = 24.0 * 60.0 * 60.0
    if !seconds.isFinite || seconds <= 0 {
        return 0
    }
    return (seconds / secondsPerDay).rounded(.down) * secondsPerDay
}

private func today() -> Double {
    roundDownToDay(Date().timeIntervalSince1970)
}

// std::max, which keeps the first argument unless the second is greater (Swift's max differs for a NaN).
private func stdMax(_ a: Double, _ b: Double) -> Double {
    a < b ? b : a
}

private func evictionTier(_ signals: UInt8) -> EvictionTier {
    if signals & ~firstPartySignals != 0 {
        return .credentialEvidence
    }
    if signals & Signal.firstPartyUserGesture.rawValue != 0 {
        return .gestured
    }
    return .visitOnly
}

private struct EvictionCandidate {
    var tier: EvictionTier
    var lastUpdated: Double
    var randomKey: UInt32
    var domain: Swift.String
}

// std::tie(tier, lastUpdated, randomKey) < std::tie(...).
private func evictsBefore(_ a: EvictionCandidate, _ b: EvictionCandidate) -> Bool {
    if a.tier != b.tier {
        return a.tier.rawValue < b.tier.rawValue
    }
    if a.lastUpdated < b.lastUpdated {
        return true
    }
    if b.lastUpdated < a.lastUpdated {
        return false
    }
    return a.randomKey < b.randomKey
}

// libc++'s std::__sort3 for elements it compares with a function (no branchless form): true if it swapped.
private func sort3(_ c: inout [EvictionCandidate], _ x: Int, _ y: Int, _ z: Int) -> Bool {
    if !evictsBefore(c[y], c[x]) {
        if !evictsBefore(c[z], c[y]) {
            return false
        }
        c.swapAt(y, z)
        if evictsBefore(c[y], c[x]) {
            c.swapAt(x, y)
        }
        return true
    }
    if evictsBefore(c[z], c[y]) {
        c.swapAt(x, z)
        return true
    }
    c.swapAt(x, y)
    if evictsBefore(c[z], c[y]) {
        c.swapAt(y, z)
    }
    return true
}

// libc++'s std::__selection_sort: the first smallest of the rest goes to the front.
private func selectionSort(_ c: inout [EvictionCandidate], _ first: Int, _ last: Int) {
    var front = first
    while front != last - 1 {
        var smallest = front
        var index = front + 1
        while index < last {
            if evictsBefore(c[index], c[smallest]) {
                smallest = index
            }
            index += 1
        }
        if smallest != front {
            c.swapAt(front, smallest)
        }
        front += 1
    }
}

// libc++'s std::__nth_element_find_guard: moves j down to an element that goes before the one at m.
private func findGuard(_ c: [EvictionCandidate], _ i: Int, _ j: inout Int, _ m: Int) -> Bool {
    while true {
        j -= 1
        if i == j {
            return false
        }
        if evictsBefore(c[j], c[m]) {
            return true
        }
    }
}

// std::ranges::nth_element as libc++ runs it, step for step. The order of the first `count` elements decides the site
// table's layout after its shrinks, and so the order allDomains answers in.
private func selectFirst(_ count: Int, of c: inout [EvictionCandidate]) {
    guard count > 0, count < c.count else {
        return
    }
    let nth = count
    var first = 0
    var last = c.count
    while true {
        if nth == last {
            return
        }
        let length = last - first
        if length <= 1 {
            return
        }
        if length == 2 {
            last -= 1
            if evictsBefore(c[last], c[first]) {
                c.swapAt(first, last)
            }
            return
        }
        if length == 3 {
            _ = sort3(&c, first, first + 1, last - 1)
            return
        }
        if length <= 7 {
            selectionSort(&c, first, last)
            return
        }
        var m = first + length / 2
        let lastButOne = last - 1
        var swaps = sort3(&c, first, m, lastButOne) ? 1 : 0
        // *m is the median: partition [first, m) < *m and *m <= [m, last).
        var i = first
        var j = lastButOne
        if !evictsBefore(c[i], c[m]) {
            // swift-format-ignore: UseEarlyExits
            if findGuard(c, i, &j, m) {
                c.swapAt(i, j)
                swaps += 1
            } else {
                // *first == *m and *m <= all the others: partition into [first, i) == *first and *first < [i, last).
                i += 1
                j = last - 1
                if !evictsBefore(c[first], c[j]) {
                    while true {
                        if i == j {
                            return
                        }
                        if evictsBefore(c[first], c[i]) {
                            c.swapAt(i, j)
                            swaps += 1
                            i += 1
                            break
                        }
                        i += 1
                    }
                }
                if i == j {
                    return
                }
                while true {
                    while !evictsBefore(c[first], c[i]) {
                        i += 1
                    }
                    repeat {
                        j -= 1
                    } while evictsBefore(c[first], c[j])
                    if i >= j {
                        break
                    }
                    c.swapAt(i, j)
                    swaps += 1
                    i += 1
                }
                if nth < i {
                    return
                }
                first = i
                continue
            }
        }
        i += 1
        if i < j {
            while true {
                while evictsBefore(c[i], c[m]) {
                    i += 1
                }
                repeat {
                    j -= 1
                } while !evictsBefore(c[j], c[m])
                if i >= j {
                    break
                }
                c.swapAt(i, j)
                swaps += 1
                if m == i {
                    m = j
                }
                i += 1
            }
        }
        if i != m && evictsBefore(c[m], c[i]) {
            c.swapAt(i, m)
            swaps += 1
        }
        if nth == i {
            return
        }
        if swaps == 0 {
            // A perfectly partitioned sequence: done when the part holding nth is already sorted.
            if nth < i {
                j = first
                m = first
                while true {
                    j += 1
                    if j == i {
                        return
                    }
                    if evictsBefore(c[j], c[m]) {
                        break
                    }
                    m = j
                }
            } else {
                j = i
                m = i
                while true {
                    j += 1
                    if j == last {
                        return
                    }
                    if evictsBefore(c[j], c[m]) {
                        break
                    }
                    m = j
                }
            }
        }
        if nth < i {
            last = i
        } else {
            i += 1
            first = i
        }
    }
}

// The store's state, confined to the main run loop; its persistence is confined to the work queue. Every task queued
// holds the model weakly, as the C++ held a ThreadSafeWeakPtr: a task that runs after the last release does no work.
// The answers hop back with callOnMainRunLoopWithBlock, as callOnMainRunLoop did.
@MainActor
private final class IsolatedSiteModel {
    nonisolated let slot = PersistenceSlot()
    nonisolated let isPersistent: Bool
    nonisolated let token: UInt64
    // Set by the facade's deinit, which may run while this model is still held by a task's strong upgrade: becomeReady
    // then drops the ready waiters' ids uncalled, as the C++ destroyed m_readyCompletionHandlers uncalled.
    nonisolated let ownerGone = Atomic<Bool>(false)
    private var hasFetcher: Bool
    private var additionalSites: [Swift.String]
    private var maximumSiteCount = defaultMaximumSiteCount
    private var sites = OrderedSites()
    private var loadWaiters: [LoadWaiter] = []
    private var readyWaiters: [UInt64] = []
    private var isLoaded = false
    // Read by the facade's isReady() on any thread, as the C++ read m_isReady without a check.
    nonisolated let readyFlag = Atomic<Bool>(false)
    private var isReady: Bool {
        get { readyFlag.load(ordering: .acquiring) }
        set { readyFlag.store(newValue, ordering: .releasing) }
    }
    // Read by the facade's didFetchUserInteractionDomains on any thread: the C++ read m_importSuppressed before its
    // first main-run-loop check.
    nonisolated let suppressedFlag = Atomic<Bool>(false)
    private var importSuppressed: Bool {
        get { suppressedFlag.load(ordering: .acquiring) }
        set { suppressedFlag.store(newValue, ordering: .releasing) }
    }
    private var isImportingUserInteractions = false
    // The removals the load ran hold their store until the load's own task ends (releaseHold).
    private var isFinishingLoad = false
    private var loadHolds: [UInt64] = []

    nonisolated init(directoryPath: Swift.String, token: UInt64, hasFetcher: Bool, additionalSites: [Swift.String]) {
        self.isPersistent = !directoryPath.isEmpty
        self.token = token
        self.hasFetcher = hasFetcher
        self.additionalSites = additionalSites
    }

    // Nothing main-confined is touched: the slot goes to the queue, where the persistence is destroyed. This may run on
    // the queue, after a task's weak upgrade, where the C++ destructor would have been sent to the main run loop.
    deinit {
        let slot = slot
        workQueue.async { withExtendedLifetime(slot) {} }
    }

    // A store with no directory is loaded and ready at once: becomeReady is what had the RELEASE_ASSERT.
    func startWithoutPersistence() {
        isLoaded = true
        becomeReady()
    }

    // The load touches nothing main-confined until its answer, so this runs where the C++ constructor did, with no check.
    nonisolated func startLoading(directoryPath: Swift.String) {
        workQueue.async { [weak self] in
            guard let self else {
                return
            }
            let loaded = self.slot.persistence.withLock { persistence -> (sites: [IsolatedSiteRecord], didImport: Bool) in
                let made = IsolatedSitePersistence(directoryPath: directoryPath)
                persistence = made
                return (made.allSites(), made.didImportUserInteractions())
            }
            WTF.callOnMainRunLoopWithBlock {
                MainActor.assumeIsolated {
                    self.didLoadSites(loaded.sites, loaded.didImport)
                }
            }
        }
    }

    // MARK: Loading and the import

    private func didLoadSites(_ loaded: [IsolatedSiteRecord], _ didImportUserInteractions: Bool) {
        isFinishingLoad = true
        defer {
            isFinishingLoad = false
            let holds = loadHolds
            loadHolds = []
            for hold in holds {
                VoidHandlerBoxes.shared.call(owner: token, hold)
            }
        }
        // The C++ load made a HashMap of the rows (allSites(), in row order), a second one of the rows with a signal (in
        // the first one's iteration order), and added that to the store's map in its iteration order, so the layout of
        // colliding domains is the one of the third table, not of the rows' order: the same two round trips through a
        // HashSet of the same domains give the order the store's `order` set must see them in.
        var rows = DomainMap<IsolatedSiteRecord>()
        var rowsOrder = WebKit.RegistrableDomainHashSet()
        for record in loaded {
            rows[record.domain] = record
            WebKit.addRegistrableDomain(&rowsOrder, WebCore.RegistrableDomain.fromRawString(consuming: WTF.String(record.domain)))
        }
        let rowDomains = WebKit.registrableDomainVector(&rowsOrder)
        var loadedEntries = DomainMap<SiteEntry>()
        var loadedOrder = WebKit.RegistrableDomainHashSet()
        for rowIndex in 0..<rowDomains.size() {
            let rowName = WebKit.registrableDomainString(rowDomains[rowIndex]).description
            guard let record = rows[rowName] else {
                continue
            }
            // A bit written by a newer WebKit has no meaning here.
            let signals = UInt8(truncatingIfNeeded: record.signals & UInt64(persistedSignals))
            if signals == 0 {
                continue
            }
            loadedEntries[rowName] = SiteEntry(lastUpdated: record.lastUpdated, signals: signals)
            WebKit.addRegistrableDomain(&loadedOrder, WebCore.RegistrableDomain.fromRawString(consuming: WTF.String(rowName)))
        }
        let loadedDomains = WebKit.registrableDomainVector(&loadedOrder)
        for index in 0..<loadedDomains.size() {
            let domain = WebKit.registrableDomainString(loadedDomains[index]).description
            guard let loadedEntry = loadedEntries[domain] else {
                continue
            }
            guard var entry = sites[domain] else {
                sites[domain] = loadedEntry
                continue
            }
            // A signal recorded while the load was in flight was written after the load read the table, so the row on
            // disk no longer carries what was just read back.
            entry.signals |= loadedEntry.signals
            entry.lastUpdated = stdMax(entry.lastUpdated, loadedEntry.lastUpdated)
            sites[domain] = entry
            saveSite(domain, entry)
        }

        isLoaded = true

        evictSitesIfNeeded()

        let waiters = loadWaiters
        loadWaiters = []
        for waiter in waiters {
            run(waiter)
        }

        if didImportUserInteractions || !hasFetcher {
            becomeReady()
            return
        }

        importUserInteractions()
    }

    private func importUserInteractions() {
        // The fetch is the C++ facade's: it finds the facade by this store's token. A token that finds no facade (it was
        // released while a task was queued) answers like a fetcher that has no data: ready, and no import flag written.
        if !WebKit.isolatedSiteStoreFetchUserInteractions(token) {
            becomeReady()
        }
    }

    func didFetchUserInteractionDomains(_ hasValue: Bool, _ domains: [Swift.String], _ times: [Double]) {
        // A removal arrived while this was in flight and has already recorded the import as done.
        if importSuppressed {
            return
        }

        // Leave the import flag in database unset so a later launch can import if tracking prevention is turned on.
        if !hasValue {
            becomeReady()
            return
        }

        let now = today()
        let wasImporting = isImportingUserInteractions
        isImportingUserInteractions = true
        for (index, domain) in domains.enumerated() {
            // RegistrableDomain::isEmpty: the facade hands the names over as strings, and an empty domain's is "nullOrigin".
            if domain.isEmpty || domain == "nullOrigin" {
                continue
            }
            var lastUpdated = roundDownToDay(times[index])
            if lastUpdated == 0 || lastUpdated > now {
                lastUpdated = now
            }
            recordSignals(domain, firstPartySignals, lastUpdated)
        }
        isImportingUserInteractions = wasImporting
        evictSitesIfNeeded()

        queuePersistenceWork { $0.setDidImportUserInteractions() }

        becomeReady()
    }

    private func becomeReady() {
        // Injected after the load and any import so that nothing written here reaches the database. Only the signal is
        // added: stamping lastUpdated would make a real visit on the same day look already recorded and so never be
        // written.
        let additional = additionalSites
        additionalSites = []
        for domain in additional {
            var entry = sites[domain] ?? SiteEntry()
            entry.signals |= Signal.firstPartyVisit.rawValue
            sites[domain] = entry
        }

        isReady = true

        let waiters = readyWaiters
        readyWaiters = []
        if ownerGone.load(ordering: .acquiring) {
            return
        }
        for id in waiters {
            VoidHandlerBoxes.shared.call(owner: token, id)
        }
    }

    func skipImport() {
        if importSuppressed {
            return
        }

        importSuppressed = true

        hasFetcher = false

        if isPersistent {
            queuePersistenceWork { $0.setDidImportUserInteractions() }
        }

        if isLoaded && !isReady {
            becomeReady()
        }
    }

    // MARK: Waiting

    func whenReady(_ id: UInt64) {
        if isReady {
            VoidHandlerBoxes.shared.call(owner: token, id)
            return
        }
        readyWaiters.append(id)
    }

    func whenLoaded(_ waiter: LoadWaiter) {
        if isLoaded {
            run(waiter)
            return
        }
        loadWaiters.append(waiter)
    }

    private func run(_ waiter: LoadWaiter) {
        switch waiter {
        case .allDomains(let id):
            RegistrableDomainVectorHandlerBoxes.shared.call(owner: token, id, sites.domains())
        case .removeAll(let id, let hold):
            sites.removeAll()
            finishRemoval(id) { $0.deleteAllSites() }
            releaseHold(hold)
        case .removeUpdatedSince(let cutoff, let id, let hold):
            sites.removeAll { $0.lastUpdated >= cutoff }
            finishRemoval(id) { $0.deleteSitesUpdatedSince(cutoff) }
            releaseHold(hold)
        case .removeSites(let domains, let id, let hold):
            for domain in domains {
                sites.removeValue(forKey: domain)
            }
            finishRemoval(id) { $0.deleteSites(domains) }
            releaseHold(hold)
        }
    }

    // The C++ lambda that waited for the load held the store until it ended; the one that ran in the load's own task
    // ended with that task, whose strong reference outlives the import's start (didLoadSites), so the holds wait for it.
    private func releaseHold(_ hold: UInt64) {
        if isFinishingLoad {
            loadHolds.append(hold)
            return
        }
        VoidHandlerBoxes.shared.call(owner: token, hold)
    }

    // Answers a removal: at once when the store is not persistent, and otherwise after the persistence did the same on
    // the work queue. The answer is made on the main run loop whether or not the model is still alive.
    private func finishRemoval(_ id: UInt64, _ work: @escaping @Sendable (IsolatedSitePersistence) -> Void) {
        if !isPersistent {
            VoidHandlerBoxes.shared.call(owner: token, id)
            return
        }
        // The task holds the handler, not the store: it answers after the last release, as the C++ task did.
        let answer = VoidHandlerBoxes.shared.detach(owner: token, id)
        workQueue.async { [weak self] in
            self?.slot.persistence
                .withLock { persistence in
                    if let persistence {
                        work(persistence)
                    }
                }
            WTF.callOnMainRunLoopWithBlock {
                VoidHandlerBoxes.shared.call(owner: 0, answer)
            }
        }
    }

    private func queuePersistenceWork(_ work: @escaping @Sendable (IsolatedSitePersistence) -> Void) {
        workQueue.async { [weak self] in
            self?.slot.persistence
                .withLock { persistence in
                    if let persistence {
                        work(persistence)
                    }
                }
        }
    }

    // MARK: Signals and eviction

    func addSite(_ domain: Swift.String, _ signal: UInt8) {
        recordSignals(domain, signal, today())
    }

    private func saveSite(_ domain: Swift.String, _ entry: SiteEntry) {
        if !isPersistent {
            return
        }
        let signals = UInt64(entry.signals)
        let lastUpdated = entry.lastUpdated
        queuePersistenceWork { $0.setRecordForSite(domain, signals: signals, lastUpdated: lastUpdated) }
    }

    private func recordSignals(_ domain: Swift.String, _ signals: UInt8, _ lastUpdated: Double) {
        var entry = sites[domain] ?? SiteEntry()
        if sites[domain] == nil {
            sites[domain] = entry
        }
        if entry.signals & signals == signals && entry.lastUpdated >= lastUpdated {
            return
        }

        entry.signals |= signals
        entry.lastUpdated = stdMax(entry.lastUpdated, lastUpdated)
        sites[domain] = entry
        saveSite(domain, entry)

        evictSitesIfNeeded()
    }

    func setMaximumSiteCountForTesting(_ count: UInt32) {
        maximumSiteCount = count
        evictSitesIfNeeded()
    }

    private func evictSitesIfNeeded() {
        if !isLoaded || isImportingUserInteractions {
            return
        }

        if sites.count <= Int(maximumSiteCount) {
            return
        }

        // When tier and day (lastUpdated has day granularity) both tie, pick the victim at random to avoid eviction
        // pathology.
        var candidates = sites.inOrder()
            .map { domain, entry in
                EvictionCandidate(
                    tier: evictionTier(entry.signals),
                    lastUpdated: entry.lastUpdated,
                    randomKey: UInt32.random(in: UInt32.min...UInt32.max),
                    domain: domain
                )
            }

        let evictionCount = sites.count - Int(maximumSiteCount)
        selectFirst(evictionCount, of: &candidates)
        candidates.removeLast(candidates.count - evictionCount)

        let evictedDomains = candidates.map { $0.domain }

        let visitOnly = candidates.filter { $0.tier == .visitOnly }.count
        let gestured = candidates.filter { $0.tier == .gestured }.count
        let credentialEvidence = candidates.filter { $0.tier == .credentialEvidence }.count
        // RELEASE_LOG in the C++ (IsolatedSiteStore.cpp:337-343): `releaseLog` is a NullLogger where it is disabled (Logging.swift).
        let total = UInt32(sites.count)
        let cap = maximumSiteCount
        WebKit.LogChannel.Storage().releaseLog
            .log(
                "IsolatedSiteStore::evictSitesIfNeeded evicted \(UInt32(evictionCount)) of \(total) sites to reach a cap of \(cap) (visit-only \(visitOnly), gestured \(gestured), credential evidence \(credentialEvidence))"
            )

        for domain in evictedDomains {
            sites.removeValue(forKey: domain)
        }

        if !isPersistent {
            return
        }

        queuePersistenceWork { $0.deleteSites(evictedDomains) }
    }

    // MARK: Questions

    func reasonsFor(_ domain: Swift.String) -> UInt8 {
        sites[domain]?.signals ?? 0
    }

    func containsDomain(_ domain: Swift.String) -> Bool {
        sites[domain] != nil
    }
}

// What IsolatedSiteStore (C++) calls: its members are forwarders to these, which hold the main-run-loop checks the C++
// members made. The domains cross as strings, the signals as the C++ enum's bytes, a completion handler as an id of a
// box a holder keeps (WebsiteDataHandlerHolder.swift).
@_expose(Cxx)
final class IsolatedSiteState: Sendable {
    private let model: IsolatedSiteModel

    @used
    init(databaseDirectoryPath: consuming WTF.String, hasFetcher: Bool, additionalSites: consuming WebKit.RegistrableDomainVector) {
        assert(WTF.isMainRunLoop())
        let path = databaseDirectoryPath.description
        var additional: [Swift.String] = []
        for site in additionalSites {
            additional.append(WebKit.registrableDomainString(site).description)
        }
        let model = IsolatedSiteModel(directoryPath: path, token: makeToken(), hasFetcher: hasFetcher, additionalSites: additional)
        self.model = model
        // The C++ constructor had only ASSERT(isMainRunLoop()); its becomeReady, for a store with no directory, had the
        // RELEASE_ASSERT, and so has the main-actor call that replaces it.
        if model.isPersistent {
            model.startLoading(directoryPath: path)
        } else {
            MainActor.assumeIsolated {
                model.startWithoutPersistence()
            }
        }
    }

    // ~IsolatedSiteStore ran the destructor of m_readyCompletionHandlers on the main run loop, as this runs: the handlers
    // still waiting are destroyed uncalled (IsolatedSiteStore.cpp:118-126; line 124 asserts the list is empty, so the C++
    // never answers one either). The model may outlive this: ownerGone makes its becomeReady drop the ids it still holds
    // without calling them, so no call finds a discarded box.
    deinit {
        model.ownerGone.store(true, ordering: .releasing)
        VoidHandlerBoxes.shared.discard(owner: model.token)
    }

    @used
    func token() -> UInt64 {
        model.token
    }

    // FIXME: (rdar://193738752) The members below are nonisolated: Swift leaves a global-actor member of an @_expose(Cxx)
    // class out of the generated header. Each runs its body in MainActor.assumeIsolated, which traps off the main thread,
    // but isReady() and an empty removeSites(), which do not.
    @used
    func addSite(_ domain: consuming WTF.String, _ signal: UInt8) {
        let name = domain.description
        MainActor.assumeIsolated {
            model.addSite(name, signal)
        }
    }

    @used
    func reasonsFor(_ domain: consuming WTF.String, _ isHighValueFraudTarget: Bool) -> UInt8 {
        let name = domain.description
        // The facade's C++ answers the fraud-target bit (the controller is C++, under ENABLE(ADVANCED_PRIVACY_PROTECTIONS)).
        let signals = MainActor.assumeIsolated {
            model.reasonsFor(name)
        }
        return isHighValueFraudTarget ? signals | Signal.highValueFraudTarget.rawValue : signals
    }

    @used
    func containsDomain(_ domain: consuming WTF.String) -> Bool {
        let name = domain.description
        return MainActor.assumeIsolated {
            model.containsDomain(name)
        }
    }

    @used
    func isReady() -> Bool {
        model.readyFlag.load(ordering: .acquiring)
    }

    // The five entries that take a box keep its handler past their return. Its queue is the main run loop: the handler is
    // made there by the callers listed on each entry, and called there.
    // Queue: the main run loop.
    // Callers: IsolatedSiteStore::whenReady, called by BrowsingContextGroup.cpp:97 (WebCore, main run loop).
    @used
    func whenReady(_ box: WebKit.VoidHandlerBox) {
        let id = VoidHandlerBoxes.shared.park(owner: model.token, box)
        MainActor.assumeIsolated {
            model.whenReady(id)
        }
    }

    // Queue: the main run loop.
    // Callers: IsolatedSiteStore::allDomains, called by the fetch (the Swift WebsiteDataStore.fetchData).
    @used
    func allDomains(_ box: WebKit.RegistrableDomainVectorHandlerBox) {
        let id = RegistrableDomainVectorHandlerBoxes.shared.park(owner: model.token, box)
        MainActor.assumeIsolated {
            model.whenLoaded(.allDomains(id))
        }
    }

    // The facade has cleared its fetcher before this is called.
    // Queue: the main run loop.
    // Callers: IsolatedSiteStore::removeAllSites, called by the removal by date (the Swift WebsiteDataStore.removeData).
    @used
    func removeAllSites(_ box: WebKit.VoidHandlerBox, _ hold: WebKit.VoidHandlerBox) {
        let id = VoidHandlerBoxes.shared.park(owner: model.token, box)
        let holdID = VoidHandlerBoxes.shared.park(owner: model.token, hold)
        MainActor.assumeIsolated {
            model.skipImport()
            model.whenLoaded(.removeAll(id, hold: holdID))
        }
    }

    // Queue: the main run loop.
    // Callers: IsolatedSiteStore::removeSitesUpdatedSince, called by the removal by date (the Swift WebsiteDataStore.removeData).
    @used
    func removeSitesUpdatedSince(_ modifiedSince: Double, _ box: WebKit.VoidHandlerBox, _ hold: WebKit.VoidHandlerBox) {
        let id = VoidHandlerBoxes.shared.park(owner: model.token, box)
        let holdID = VoidHandlerBoxes.shared.park(owner: model.token, hold)
        // Rounding the cutoff down too makes this over-delete rather than under-delete.
        let cutoff = roundDownToDay(modifiedSince)
        MainActor.assumeIsolated {
            model.whenLoaded(.removeUpdatedSince(cutoff, id, hold: holdID))
        }
    }

    // Queue: the main run loop.
    // Callers: IsolatedSiteStore::removeSites, called by the removal of records
    // (WebsiteDataStore::removeData(OptionSet<WebsiteDataType>, const Vector<WebsiteDataRecord>&)).
    @used
    func removeSites(_ domains: consuming WebKit.RegistrableDomainVector, _ box: WebKit.VoidHandlerBox, _ hold: WebKit.VoidHandlerBox) {
        let id = VoidHandlerBoxes.shared.park(owner: model.token, box)
        let holdID = VoidHandlerBoxes.shared.park(owner: model.token, hold)
        if domains.isEmpty() {
            VoidHandlerBoxes.shared.call(owner: model.token, id)
            VoidHandlerBoxes.shared.call(owner: model.token, holdID)
            return
        }
        var names: [Swift.String] = []
        for domain in domains {
            names.append(WebKit.registrableDomainString(domain).description)
        }
        MainActor.assumeIsolated {
            model.whenLoaded(.removeSites(names, id, hold: holdID))
        }
    }

    @used
    func setMaximumSiteCountForTesting(_ count: UInt32) {
        MainActor.assumeIsolated {
            model.setMaximumSiteCountForTesting(count)
        }
    }

    // The answer of the user-interaction fetcher, given by the facade's handler: the domains and the times in the
    // fetched map's iteration order, so that the signals are recorded, and written, in the order the C++ recorded them.
    // The C++ checked the main run loop on each path but an answer after a removal had suppressed the import.
    @used
    func didFetchUserInteractionDomains(
        _ hasValue: Bool,
        _ fetched: consuming WebKit.RegistrableDomainVector,
        _ fetchedSeconds: consuming WebKit.DoubleVector
    ) {
        var names: [Swift.String] = []
        for domain in fetched {
            names.append(WebKit.registrableDomainString(domain).description)
        }
        var seconds: [Double] = []
        for time in fetchedSeconds {
            seconds.append(time)
        }
        // An answer after a removal suppressed the import does nothing and checks nothing, as the C++ lambda returned first.
        if model.suppressedFlag.load(ordering: .acquiring) {
            return
        }
        MainActor.assumeIsolated {
            model.didFetchUserInteractionDomains(hasValue, names, seconds)
        }
    }
}
