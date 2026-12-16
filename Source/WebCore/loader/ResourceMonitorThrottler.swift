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

internal import Synchronization
public import WebCore_Private.Core.ResourceMonitorPersistence
internal import WebCore_Private.Core.ResourceMonitorThrottlerHolder
#if canImport(os)
internal import os
#endif
#if os(macOS) || os(iOS) || os(tvOS) || os(watchOS) || os(visionOS)
internal import wtf.Core.cocoa.MainThreadBlocks
#endif

/// A map from UTF-16 code-unit keys to values that iterates in WTF::HashMap<String, Value>'s order (HashTable.h).
struct OrderedStringMap<Value> {
    fileprivate enum Slot {
        case empty
        case deleted
        case full(key: [UInt16], hash: UInt32, value: Value)
    }

    private var slots: [Slot] = []
    private var deletedCount = 0
    private(set) var count = 0

    init() {
    }

    /// The entries in iteration order.
    var entries: [(key: [UInt16], value: Value)] {
        slots.compactMap { slot in
            guard case .full(let key, _, let value) = slot else {
                return nil
            }
            return (key, value)
        }
    }

    /// HashMap::ensure: calls `body` with the value for `key`, first adding `makeValue()` for it when it is absent.
    mutating func ensure<Result>(
        _ key: [UInt16],
        _ makeValue: () -> Value,
        _ body: (inout Value) -> Result
    ) -> Result {
        let hash = RapidStringHash.hash(key)
        let index = find(key, hash: hash) ?? add(key, hash: hash, makeValue())
        return modifyValue(at: index, body)
    }

    /// HashMap::remove(key).
    mutating func remove(_ key: [UInt16]) {
        guard let index = find(key, hash: RapidStringHash.hash(key)) else {
            return
        }
        let shrinkAfterRemove = Self.shouldShrink(keyCount: count - 1, tableSize: slots.count)
        slots[index] = .deleted
        count -= 1
        deletedCount += 1
        if shrinkAfterRemove {
            rehash(tableSize: slots.count / 2)
        }
    }

    /// HashMap::removeIf: removes each entry for whose value `shouldRemove` returns true, which may change the value.
    mutating func removeIf(_ shouldRemove: (inout Value) -> Bool) {
        guard !slots.isEmpty else {
            return
        }
        for index in slots.indices.reversed() {
            guard case .full = slots[index] else {
                continue
            }
            if modifyValue(at: index, shouldRemove) {
                slots[index] = .deleted
                count -= 1
                deletedCount += 1
            }
        }
        if Self.shouldShrink(keyCount: count, tableSize: slots.count) {
            rehash(tableSize: HashTableCapacity.bestTableSize(keyCount: count))
        }
    }

    /// HashMap::clear.
    mutating func clear() {
        slots = []
        count = 0
        deletedCount = 0
    }

    private func find(_ key: [UInt16], hash: UInt32) -> Int? {
        guard !slots.isEmpty else {
            return nil
        }
        let mask = slots.count - 1
        var index = Int(hash) & mask
        var probeCount = 0
        while true {
            switch slots[index] {
            case .empty:
                return nil
            case .full(let existingKey, let existingHash, _) where existingHash == hash && existingKey == key:
                return index
            default:
                index = HashTableHashing.nextProbeIndex(index, probeCount: &probeCount, mask: mask)
            }
        }
    }

    /// Adds `key`, which the map does not hold, and returns its slot after any expansion.
    private mutating func add(_ key: [UInt16], hash: UInt32, _ value: Value) -> Int {
        if slots.isEmpty {
            rehash(tableSize: HashTableCapacity.minimumTableSize)
        }
        let mask = slots.count - 1
        var index = Int(hash) & mask
        var probeCount = 0
        var deletedIndex: Int?
        while true {
            switch slots[index] {
            case .full:
                break
            case .deleted:
                deletedIndex = index
            case .empty:
                if let deletedIndex {
                    index = deletedIndex
                    deletedCount -= 1
                }
                slots[index] = .full(key: key, hash: hash, value: value)
                count += 1
                guard HashTableCapacity.shouldExpand(keyCount: count + deletedCount, tableSize: slots.count) else {
                    return index
                }
                rehash(tableSize: HashTableCapacity.expandedTableSize(keyCount: count, tableSize: slots.count))
                // swift-format-ignore: NeverForceUnwrap
                return find(key, hash: hash)!
            }
            index = HashTableHashing.nextProbeIndex(index, probeCount: &probeCount, mask: mask)
        }
    }

    private mutating func modifyValue<Result>(at index: Int, _ body: (inout Value) -> Result) -> Result {
        guard case .full(let key, let hash, var value) = slots[index] else {
            preconditionFailure("modifyValue(at:) of a slot without an entry")
        }
        // Leave no second reference to the value's storage while it changes.
        slots[index] = .empty
        let result = body(&value)
        slots[index] = .full(key: key, hash: hash, value: value)
        return result
    }

    private mutating func rehash(tableSize: Int) {
        let oldSlots = slots
        slots = Array(repeating: .empty, count: tableSize)
        deletedCount = 0
        let mask = tableSize - 1
        for case .full(let key, let hash, let value) in oldSlots {
            var index = Int(hash) & mask
            var probeCount = 0
            while case .full = slots[index] {
                index = HashTableHashing.nextProbeIndex(index, probeCount: &probeCount, mask: mask)
            }
            slots[index] = .full(key: key, hash: hash, value: value)
        }
    }

    private static func shouldShrink(keyCount: Int, tableSize: Int) -> Bool {
        keyCount * 6 < tableSize && tableSize > HashTableCapacity.minimumTableSize
    }
}

extension OrderedStringMap: Sendable where Value: Sendable {
}

extension OrderedStringMap.Slot: Sendable where Value: Sendable {
}

/// String::hash(): RapidHash over the string's characters, one byte each when they are all Latin-1 and otherwise the
/// UTF-16 code units' little-endian bytes, masked to its low 24 bits (StringHasher::maskHash), never 0.
enum RapidStringHash {
    private static let secret: (UInt64, UInt64, UInt64) = (0x2d35_8dcc_aa6c_78a5, 0x8bb8_4b93_962e_acc9, 0x4b33_a62e_d433_d4a3)

    static func hash(_ codeUnits: [UInt16]) -> UInt32 {
        let fullHash =
            codeUnits.allSatisfy { $0 <= 0xFF }
            ? rapidHash(byteCount: codeUnits.count) { UInt8(truncatingIfNeeded: codeUnits[$0]) }
            : rapidHash(byteCount: 2 * codeUnits.count) { UInt8(truncatingIfNeeded: codeUnits[$0 >> 1] >> (8 * ($0 & 1))) }
        let hash = UInt32(truncatingIfNeeded: fullHash) & 0x00FF_FFFF
        return hash == 0 ? 0x0080_0000 : hash
    }

    private static func mix(_ a: UInt64, _ b: UInt64) -> UInt64 {
        let product = a.multipliedFullWidth(by: b)
        return product.low ^ product.high
    }

    /// RapidHash::rapidhashImpl over `byteCount` bytes, the one at each offset read by `byte`.
    private static func rapidHash(byteCount length: Int, _ byte: (Int) -> UInt8) -> UInt64 {
        func read(_ offset: Int, _ byteCount: Int) -> UInt64 {
            (0..<byteCount).reduce(0) { result, index in result | UInt64(byte(offset + index)) << (8 * index) }
        }
        var seed = mix(secret.0, secret.1) ^ UInt64(length)
        var a: UInt64
        var b: UInt64
        if length <= 16 {
            if length >= 4 {
                let delta = length >= 8 ? 4 : 0
                a = read(0, 4) << 32 | read(length - 4, 4)
                b = read(delta, 4) << 32 | read(length - 4 - delta, 4)
            } else if length > 0 {
                a = UInt64(byte(0)) << 56 | UInt64(byte(length >> 1)) << 32 | UInt64(byte(length - 1))
                b = 0
            } else {
                a = 0
                b = 0
            }
        } else {
            var remaining = length
            var offset = 0
            if remaining > 48 {
                var seed1 = seed
                var seed2 = seed
                repeat {
                    seed = mix(read(offset, 8) ^ secret.0, read(offset + 8, 8) ^ seed)
                    seed1 = mix(read(offset + 16, 8) ^ secret.1, read(offset + 24, 8) ^ seed1)
                    seed2 = mix(read(offset + 32, 8) ^ secret.2, read(offset + 40, 8) ^ seed2)
                    offset += 48
                    remaining -= 48
                } while remaining >= 48
                seed ^= seed1 ^ seed2
            }
            if remaining > 16 {
                seed = mix(read(offset, 8) ^ secret.2, read(offset + 8, 8) ^ seed ^ secret.1)
                if remaining > 32 {
                    seed = mix(read(offset + 16, 8) ^ secret.2, read(offset + 24, 8) ^ seed)
                }
            }
            a = read(offset + remaining - 16, 8)
            b = read(offset + remaining - 8, 8)
        }
        a ^= secret.1
        b ^= seed
        let product = a.multipliedFullWidth(by: b)
        return mix(product.low ^ secret.0 ^ UInt64(length), product.high ^ secret.1)
    }
}

/// The resource monitor throttler's limits: at most `count` accesses for a host in any `duration` seconds, and at most
/// `maxHosts` hosts remembered once an access is granted.
struct ResourceMonitorThrottlerConfiguration: Sendable {
    var count: Int
    var duration: Double
    let maxHosts: Int
}

/// One host's access times within the throttler's duration, and the newest time it was granted an access.
struct ResourceMonitorThrottlerHostAccesses: Sendable {
    /// In ascending order; only the count and the oldest time are read.
    private var accessTimes: [Double] = []
    private(set) var newestAccessTime = -Double.infinity

    /// Grants an access at `time` and records it, unless `count` accesses remain after expiring the old ones.
    mutating func recordAccessIfAllowed(at time: Double, _ configuration: ResourceMonitorThrottlerConfiguration) -> Bool {
        expireAccesses(at: time, configuration)
        if accessTimes.count >= configuration.count {
            return false
        }
        accessTimes.insert(time, at: accessTimes.firstIndex { $0 > time } ?? accessTimes.endIndex)
        if newestAccessTime < time {
            newestAccessTime = time
        }
        return true
    }

    /// Removes the access times that are not after `time` less the duration.
    mutating func expireAccesses(at time: Double, _ configuration: ResourceMonitorThrottlerConfiguration) {
        let expirationTime = time - configuration.duration
        accessTimes.removeFirst(accessTimes.firstIndex { $0 > expirationTime } ?? accessTimes.endIndex)
    }

    var hasNoAccesses: Bool { accessTimes.isEmpty }
}

/// The resource monitor throttler's hosts, used on the throttler holder's work queue only.
///
/// The hosts iterate in the order of a `WTF::HashMap<String, Value>`, which decides the host forgotten when two have
/// the same newest access time.
struct ResourceMonitorThrottlerState: Sendable {
    var configuration: ResourceMonitorThrottlerConfiguration
    private var hosts = OrderedStringMap<ResourceMonitorThrottlerHostAccesses>()

    init(_ configuration: ResourceMonitorThrottlerConfiguration) {
        self.configuration = configuration
    }

    /// Grants an access for `host` at `time` and records it, if its count allows; then forgets hosts over the limit.
    mutating func tryAccess(_ host: [UInt16], _ time: Double) -> Bool {
        guard recordAccess(host, time) else {
            return false
        }
        maintainHosts(time)
        return true
    }

    /// Grants an access for `host` at `time` and records it, if its count allows, without forgetting any host.
    mutating func recordAccess(_ host: [UInt16], _ time: Double) -> Bool {
        let configuration = configuration
        return hosts.ensure(host, ResourceMonitorThrottlerHostAccesses.init) {
            $0.recordAccessIfAllowed(at: time, configuration)
        }
    }

    /// Over `maxHosts` hosts, forgets the hosts with no access left at `time`, then those with the oldest newest access.
    mutating func maintainHosts(_ time: Double) {
        guard hosts.count > configuration.maxHosts else {
            return
        }
        let configuration = configuration
        hosts.removeIf {
            $0.expireAccesses(at: time, configuration)
            return $0.hasNoAccesses
        }
        while hosts.count > configuration.maxHosts {
            removeOldestHost()
        }
    }

    mutating func clear() {
        hosts.clear()
    }

    /// Forgets the first host in iteration order with the oldest newest access time.
    private mutating func removeOldestHost() {
        var oldest = Double.infinity
        var oldestHost: [UInt16]?
        for entry in hosts.entries where entry.value.newestAccessTime < oldest {
            oldest = entry.value.newestAccessTime
            oldestHost = entry.key
        }
        guard let oldestHost else {
            preconditionFailure("removeOldestHost() of hosts that were all last accessed at infinity")
        }
        hosts.remove(oldestHost)
    }
}

// MARK: ResourceMonitorThrottlerHolder entry points

private let resourceMonitorThrottlerStates = StateTable<ResourceMonitorThrottlerState>()

/// A throttler's opened database.
///
/// It is held in a struct because Swift's IRGen does not finish an Optional of
/// ResourceMonitorPersistence itself, whose class has an empty `[[no_unique_address]]` member; a dictionary's storage
/// holds Optionals of its values.
private struct ResourceMonitorThrottlerOpenedPersistence {
    let persistence: WebCore.ResourceMonitorPersistence
}

/// Each throttler's opened database, used and released on the holder's shared work queue only.
private let resourceMonitorThrottlerPersistences = Mutex<[UInt64: ResourceMonitorThrottlerOpenedPersistence]>([:])

/// Keys of destroyed holders whose last work queue job has not run; their jobs only reply.
private let destroyedResourceMonitorThrottlerHolderKeys = Mutex<Set<UInt64>>([])

extension WebCore.ResourceMonitorThrottlerHolder {
    private static func isHolderDestroyed(_ swiftKey: UInt64) -> Bool {
        destroyedResourceMonitorThrottlerHolderKeys.withLock { $0.contains(swiftKey) }
    }

    // FIXME: Remove @_optimize(none) on Linux once ThinLTO block-descriptor promotion no longer fails.
    #if os(Linux)
    @_optimize(none)
    private static func dispatchBlockOnSharedWorkQueue(_ body: @escaping @Sendable () -> Void) {
        dispatchOnSharedWorkQueue(body)
    }
    #else
    private static func dispatchBlockOnSharedWorkQueue(_ body: @escaping @Sendable () -> Void) {
        dispatchOnSharedWorkQueue(body)
    }
    #endif

    /// Runs `body` on the shared work queue, after the jobs dispatched there before it, and then `reply` with its
    /// result on the main thread, in a `callOnMainThread` job.
    private static func onThrottlerQueue<Result: Sendable>(
        _ body: @escaping @Sendable () -> Result,
        reply: @escaping @Sendable (Result) -> Void
    ) {
        // Sends only body and reply, which are Sendable.
        dispatchBlockOnSharedWorkQueue {
            let result = body()
            WTF.callOnMainThreadWithBlock { reply(result) }
        }
    }

    /// Called on the network main thread, by the inline `tryAccess` that NetworkSession and NetworkConnectionToWebProcess
    /// call; the box's handler was constructed there and is called there.
    @cxx
    @implementation
    @MainActor
    public static func tryAccess(
        _ swiftKey: UInt64,
        _ host: WTF.String,
        _ time: Double,
        _ completionHandler: WebCore.ResourceMonitorThrottlerHolder.AccessCallbackBox
    ) {
        let callbacks = ResourceMonitorThrottlerAccessCallbackHolder.shared
        let request = callbacks.park(completionHandler, owner: swiftKey)
        guard !host.isEmpty() else {
            callbacks.complete(owner: swiftKey, request: request, wasGranted: false)
            return
        }
        let host = ContentRuleListString(host).codeUnits
        onThrottlerQueue {
            accessOnThrottlerQueue(swiftKey, host, time)
        } reply: { wasGranted in
            ResourceMonitorThrottlerAccessCallbackHolder.shared.complete(owner: swiftKey, request: request, wasGranted: wasGranted)
        }
    }

    /// Called on the network main thread, by the inline `clearAllData` that NetworkSession calls; the box's handler was
    /// constructed there and is called there.
    @cxx
    @implementation
    @MainActor
    public static func clearAllData(_ swiftKey: UInt64, _ completionHandler: WebCore.ResourceMonitorThrottlerHolder.ClearCallbackBox) {
        let request = ResourceMonitorThrottlerClearCallbackHolder.shared.park(completionHandler, owner: swiftKey)
        onThrottlerQueue {
            clearOnThrottlerQueue(swiftKey)
        } reply: { _ in
            ResourceMonitorThrottlerClearCallbackHolder.shared.complete(owner: swiftKey, request: request)
        }
    }

    /// Grants an access for `host` at `time` if its count allows, and records a granted one in the database; false for
    /// the key of a destroyed holder.
    private static func accessOnThrottlerQueue(_ swiftKey: UInt64, _ host: [UInt16], _ time: Double) -> Bool {
        guard !isHolderDestroyed(swiftKey) else {
            return false
        }
        let wasGranted = resourceMonitorThrottlerStates.withState(for: swiftKey) { $0.tryAccess(host, time) }
        guard wasGranted else {
            resourceMonitoringLogger.log(
                "ResourceMonitorThrottler::Throttler denied for unloading the resource for \(Swift.String(decoding: host, as: Unicode.UTF16.self), privacy: .public)."
            )
            return false
        }
        resourceMonitoringLogger.log(
            "ResourceMonitorThrottler::Throttler granted for unloading the resource for \(Swift.String(decoding: host, as: Unicode.UTF16.self), privacy: .public)."
        )
        // The host string is made inside the lock, so that nothing outside the table's region reaches the persistence.
        resourceMonitorThrottlerPersistences.withLock {
            $0[swiftKey]?.persistence.recordAccess(WTF.makeStringFromUTF16Characters(host.span), time)
        }
        return true
    }

    /// Forgets every host and deletes every record, unless the key's holder is destroyed.
    private static func clearOnThrottlerQueue(_ swiftKey: UInt64) {
        guard !isHolderDestroyed(swiftKey) else {
            return
        }
        resourceMonitorThrottlerStates.withState(for: swiftKey) { $0.clear() }
        resourceMonitorThrottlerPersistences.withLock { $0[swiftKey]?.persistence.deleteAllRecords() }
    }

    /// The constructor's job: makes the throttler's hosts and opens its database, from which it deletes the expired
    /// records and adds the others to the hosts; does nothing for a holder already destroyed.
    @cxx
    @implementation
    static func createThrottlerState(
        _ swiftKey: UInt64,
        _ databaseDirectoryPath: WTF.String,
        _ count: Int,
        _ duration: Double,
        _ maxHosts: Int
    ) {
        guard !isHolderDestroyed(swiftKey) else {
            return
        }
        assert(maxHosts >= 1)
        resourceMonitoringLogger.log(
            "ResourceMonitorThrottler::Throttler is launching, count=\(count), duration=\(duration, format: .fixed(precision: 6)), maxHosts=\(maxHosts)"
        )
        resourceMonitorThrottlerStates.insert(for: swiftKey) {
            ResourceMonitorThrottlerState(ResourceMonitorThrottlerConfiguration(count: count, duration: duration, maxHosts: maxHosts))
        }

        resourceMonitoringLogger.log("ResourceMonitorThrottler::Opening persistence for throttler.")
        // The persistence is not Sendable, so it is made, opened and stored inside the table's lock, from the path's
        // characters; only Sendable values leave the lock. Nothing else takes the lock meanwhile.
        let path = ContentRuleListString(databaseDirectoryPath).codeUnits
        let opened: (now: Double, records: [([UInt16], Double)])? = resourceMonitorThrottlerPersistences.withLock {
            persistences in
            let persistence = WebCore.ResourceMonitorPersistence.create().ptr()
            guard persistence.openDatabase(WTF.makeStringFromUTF16Characters(path.span)) else {
                resourceMonitoringLogger.log("ResourceMonitorThrottler::Failed to setup persistence for throttler.")
                return nil
            }
            resourceMonitoringLogger.log("ResourceMonitorThrottler::Success to setup persistence for throttler.")

            let now = WTF.ContinuousApproximateTime.now().secondsSinceEpoch().value()
            persistence.deleteExpiredRecords(now, duration)
            let records = persistence.importRecords().map { (ContentRuleListString($0.host).codeUnits, $0.time) }
            persistences[swiftKey] = ResourceMonitorThrottlerOpenedPersistence(persistence: persistence)
            return (now, records)
        }
        guard let opened else {
            return
        }
        resourceMonitorThrottlerStates.withState(for: swiftKey) { state in
            var changed = false
            for (host, time) in opened.records {
                changed = state.recordAccess(host, time) || changed
            }
            if changed {
                state.maintainHosts(opened.now)
            }
        }
    }

    @cxx
    @implementation
    static func setThrottlerCountPerDuration(_ swiftKey: UInt64, _ count: Int, _ duration: Double) {
        guard !isHolderDestroyed(swiftKey) else {
            return
        }
        resourceMonitorThrottlerStates.withState(for: swiftKey) { state in
            state.configuration.count = count
            state.configuration.duration = duration
        }
    }

    /// The destructor's job, the key's last: closes the database and releases the hosts on the work queue.
    @cxx
    @implementation
    static func destroyThrottlerState(_ swiftKey: UInt64) {
        // Released inside the lock, as the persistence is not Sendable; nothing else takes the lock meanwhile.
        resourceMonitorThrottlerPersistences.withLock { persistences in
            if persistences.removeValue(forKey: swiftKey) != nil {
                resourceMonitoringLogger.log("ResourceMonitorThrottler::Closing persistence for throttler.")
            }
        }
        // Taken, not removed, so that the hosts are released after the table's lock.
        _ = resourceMonitorThrottlerStates.take(for: swiftKey)
        destroyedResourceMonitorThrottlerHolderKeys.withLock { _ = $0.remove(swiftKey) }
    }

    /// Called on the main thread: marks the key so that its queued jobs do nothing; their boxes stay parked and are still called.
    @cxx
    @implementation
    static func markHolderDestroyed(_ swiftKey: UInt64) {
        destroyedResourceMonitorThrottlerHolderKeys.withLock { _ = $0.insert(swiftKey) }
    }
}
