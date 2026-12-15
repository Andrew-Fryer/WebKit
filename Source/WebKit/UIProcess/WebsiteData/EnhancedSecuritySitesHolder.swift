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

import Dispatch
import Synchronization
import WebKit_Internal
import wtf
internal import wtf.Core.cocoa.MainThreadBlocks

// The one serial queue every holder's persistence runs on, so that creating and deleting the database file of one
// directory do not race (EnhancedSecuritySitesHolder::sharedWorkQueueSingleton).
private let workQueue = DispatchQueue(label: "EnhancedSecuritySitesHolder Work Queue")

// The persistence, which is made on the work queue and used there. The Mutex makes the access a checked one: the
// persistence (not Sendable) is reached only inside withLock, and what leaves it is a [String]. It is destroyed on the
// work queue, to which the holder's deinit hands the slot.
private final class PersistenceSlot: Sendable {
    let persistence = Mutex<EnhancedSecuritySitesPersistence?>(nil)
}

// The sites that have enhanced security, for one persistent website data store. WebsiteDataStore holds it through a
// std::unique_ptr and calls it on the main run loop; its persistence lives on the shared work queue.
//
// Each task holds its owner weakly, as the C++ held a ThreadSafeWeakPtr: a task that runs after the owner's last
// release does no work and answers an empty result, on the main run loop. A completion handler is made on the main run
// loop, arrives as a box that waits in WebsiteDataHandlerHolder.swift under this holder's owner key, and is called there by id,
// whether or not the holder is still alive; the sites that cross are Swift strings.
@_expose(Cxx)
final class EnhancedSecuritySitesHolder: Sendable {
    private let slot = PersistenceSlot()
    private let owner = makeToken()

    @used
    init(databaseDirectoryPath: consuming WTF.String) {
        assert(WTF.isMainRunLoop())
        let path = databaseDirectoryPath.description
        workQueue.async { [weak self] in
            guard let slot = self?.slot else { return }
            slot.persistence.withLock { $0 = EnhancedSecuritySitesPersistence(directoryPath: path) }
        }
    }

    deinit {
        assert(WTF.isMainRunLoop())
        // The persistence goes to the queue, as the C++ destructor handed it there.
        let slot = slot
        workQueue.async { withExtendedLifetime(slot) {} }
    }

    // The four entries that take a box keep its handler past their return, on the main run loop: the handler is made
    // there and called there.
    // Queue: the main run loop.
    // Callers: WebsiteDataStore::fetchEnhancedSecurityOnlyDomains (WebsiteDataStoreCocoa.mm), called by EnhancedSecurityTracking.cpp:67.
    @used
    func fetchEnhancedSecurityOnlyDomains(_ box: WebKit.RegistrableDomainSetHandlerBox) {
        fetch(RegistrableDomainSetHandlerBoxes.shared.park(owner: owner, box)) { $0.enhancedSecurityOnlyDomains() }
    }

    // Queue: the main run loop.
    // Callers: WebsiteDataStore::fetchAllEnhancedSecuritySites (WebsiteDataStoreCocoa.mm), called by the fetch (the Swift WebsiteDataStore.fetchData).
    @used
    func fetchAllEnhancedSecuritySites(_ box: WebKit.RegistrableDomainSetHandlerBox) {
        fetch(RegistrableDomainSetHandlerBoxes.shared.park(owner: owner, box)) { $0.allEnhancedSecuritySites() }
    }

    @used
    func trackEnhancedSecurityForDomain(_ domain: consuming WebCore.RegistrableDomain, _ reason: WebKit.EnhancedSecurity) {
        if domain.isEmpty() {
            return
        }
        let site = WebKit.registrableDomainString(domain).description
        workQueue.async { [weak self] in
            self?.slot.persistence.withLock { $0?.trackEnhancedSecurityForDomain(site, reason) }
        }
    }

    // Queue: the main run loop.
    // Callers: WebsiteDataStore::removeEnhancedSecuritySites (WebsiteDataStoreCocoa.mm), called by the removal of records
    // (WebsiteDataStore::removeData(OptionSet<WebsiteDataType>, const Vector<WebsiteDataRecord>&)).
    @used
    func deleteSites(_ sites: consuming WebKit.RegistrableDomainVector, _ box: WebKit.VoidHandlerBox) {
        let id = VoidHandlerBoxes.shared.park(owner: owner, box)
        if sites.isEmpty() {
            VoidHandlerBoxes.shared.call(owner: owner, id)
            return
        }
        var names: [Swift.String] = []
        for site in sites {
            names.append(WebKit.registrableDomainString(site).description)
        }
        let owner = owner
        workQueue.async { [weak self, names] in
            self?.slot.persistence.withLock { $0?.deleteSites(names) }
            WTF.callOnMainRunLoopWithBlock {
                VoidHandlerBoxes.shared.call(owner: owner, id)
            }
        }
    }

    // Queue: the main run loop.
    // Callers: WebsiteDataStore::removeAllEnhancedSecuritySites (WebsiteDataStoreCocoa.mm), called by the removal by date
    // (the Swift WebsiteDataStore.removeData).
    @used
    func deleteAllSites(_ box: WebKit.VoidHandlerBox) {
        let id = VoidHandlerBoxes.shared.park(owner: owner, box)
        let owner = owner
        workQueue.async { [weak self] in
            self?.slot.persistence.withLock { $0?.deleteAllSites() }
            WTF.callOnMainRunLoopWithBlock {
                VoidHandlerBoxes.shared.call(owner: owner, id)
            }
        }
    }

    // The fetches: the persistence's answer, or an empty set when the owner is gone, on the main run loop.
    private func fetch(
        _ id: UInt64,
        _ read: @escaping @Sendable (EnhancedSecuritySitesPersistence) -> [Swift.String]
    ) {
        let owner = owner
        workQueue.async { [weak self] in
            let sites = self?.slot.persistence.withLock { $0.map(read) } ?? []
            WTF.callOnMainRunLoopWithBlock {
                RegistrableDomainSetHandlerBoxes.shared.call(owner: owner, id, Self.set(of: sites))
            }
        }
    }

    private static func set(of sites: [Swift.String]) -> WebKit.RegistrableDomainHashSet {
        var result = WebKit.RegistrableDomainHashSet()
        for site in sites {
            WebKit.addRegistrableDomain(&result, WebCore.RegistrableDomain.fromRawString(consuming: WTF.String(site)))
        }
        // The C++ handed the main run loop crossThreadCopy(WTF::move(set)), which lays the entries out again.
        return WebKit.crossThreadCopyRegistrableDomains(&result)
    }
}
