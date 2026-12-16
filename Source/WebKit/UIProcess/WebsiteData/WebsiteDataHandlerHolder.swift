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

import Synchronization
import WebKit_Internal
import wtf
#if WTF_PLATFORM_COCOA
internal import wtf.Core.cocoa.MainThreadBlocks
#endif

internal func websiteDataCallOnMainRunLoop(_ body: @escaping @Sendable () -> Void) {
    #if WTF_PLATFORM_COCOA
    WTF.callOnMainRunLoopWithBlock(body)
    #else
    WebKit.callOnMainRunLoopFromSwift(consuming: .init(isolation: nil, body))
    #endif
}

// As FileSystem::pathByAppendingComponents: a "/" before each component, except the first when the base ends in one.
func pathByAppendingComponents(_ base: Swift.String, _ components: Swift.String...) -> Swift.String {
    var result = base
    for (index, component) in components.enumerated() {
        result += index == 0 && base.hasSuffix("/") ? component : "/" + component
    }
    return result
}

// The completion handlers the isolated-site state and the enhanced-security sites holder keep past the return of the
// entry that received them. C++ hands each entry a CompletionHandlerBox; the entry parks it here and
// keeps the id, and the answer calls the box by that id.
//
// FIXME: Remove each box type and its holder when the code that makes its handlers moves to Swift.
//
// Every handler waits for the main run loop: the C++ made each on it (the callers are listed on the receiving entries in
// IsolatedSiteState.swift and EnhancedSecuritySitesHolder.swift) and the C++ called each there, so each box is called,
// and a box dropped uncalled is released, on the main run loop.
//
// Each class below is the holder of one box type: a static instance that is never released, with a lock-guarded table
// keyed by the owner's identifier (never reissued) and the handler's id, and a counter. A box is called or released
// after the lock is left.

private struct HandlerKey: Hashable {
    let owner: UInt64
    let id: UInt64
}

final class VoidHandlerBoxes: Sendable, CustomReflectable {
    static let shared = VoidHandlerBoxes()

    private let boxes = Mutex<[HandlerKey: WebKit.VoidHandlerBox]>([:])
    private let lastID = Atomic<UInt64>(0)

    private init() {}

    var customMirror: Mirror { Mirror(self, children: []) }

    func park(owner: UInt64, _ box: WebKit.VoidHandlerBox) -> UInt64 {
        let id = lastID.add(1, ordering: .relaxed).newValue
        boxes.withLock { $0[HandlerKey(owner: owner, id: id)] = box }
        return id
    }

    // Called on the main run loop, where the C++ made the handler and called it.
    func call(owner: UInt64, _ id: UInt64) {
        guard let box = boxes.withLock({ $0.removeValue(forKey: HandlerKey(owner: owner, id: id)) }) else {
            preconditionFailure("A completion handler was called twice or never parked")
        }
        // Called with no lock held, by an entry the main run loop runs.
        unsafe box() // U5(main run loop): the handler's queue
    }

    // A handler whose answer is queued no longer belongs to its owner: the C++ passed it to the task (the lambda that
    // answers it holds the handler, not the owner), so the owner's destructor cannot discard it. Owner 0 is no owner's key.
    func detach(owner: UInt64, _ id: UInt64) -> UInt64 {
        boxes.withLock { table in
            // A box that is not there is call()'s to report, when the answer asks for it.
            guard let box = table.removeValue(forKey: HandlerKey(owner: owner, id: id)) else {
                return id
            }
            let detached = lastID.add(1, ordering: .relaxed).newValue
            table[HandlerKey(owner: 0, id: detached)] = box
            return detached
        }
    }

    // The owner's destructor: the handlers it still holds are destroyed uncalled, on the main run loop, as the C++
    // destroyed them with the owner.
    func discard(owner: UInt64) {
        _ = boxes.withLock { table -> [WebKit.VoidHandlerBox] in
            var own: [WebKit.VoidHandlerBox] = []
            for key in table.keys.filter({ $0.owner == owner }) {
                if let box = table.removeValue(forKey: key) {
                    own.append(box)
                }
            }
            return own
        }
    }
}

final class RegistrableDomainSetHandlerBoxes: Sendable, CustomReflectable {
    static let shared = RegistrableDomainSetHandlerBoxes()

    private let boxes = Mutex<[HandlerKey: WebKit.RegistrableDomainSetHandlerBox]>([:])
    private let lastID = Atomic<UInt64>(0)

    private init() {}

    var customMirror: Mirror { Mirror(self, children: []) }

    func park(owner: UInt64, _ box: WebKit.RegistrableDomainSetHandlerBox) -> UInt64 {
        let id = lastID.add(1, ordering: .relaxed).newValue
        boxes.withLock { $0[HandlerKey(owner: owner, id: id)] = box }
        return id
    }

    // Called on the main run loop, where the C++ made the handler and called it.
    func call(owner: UInt64, _ id: UInt64, _ domains: consuming WebKit.RegistrableDomainHashSet) {
        guard let box = boxes.withLock({ $0.removeValue(forKey: HandlerKey(owner: owner, id: id)) }) else {
            preconditionFailure("A completion handler was called twice or never parked")
        }
        // Called with no lock held, by an entry the main run loop runs.
        unsafe box(consuming: domains) // U5(main run loop): the handler's queue
    }
}

final class RegistrableDomainVectorHandlerBoxes: Sendable, CustomReflectable {
    static let shared = RegistrableDomainVectorHandlerBoxes()

    private let boxes = Mutex<[HandlerKey: WebKit.RegistrableDomainVectorHandlerBox]>([:])
    private let lastID = Atomic<UInt64>(0)

    private init() {}

    var customMirror: Mirror { Mirror(self, children: []) }

    func park(owner: UInt64, _ box: WebKit.RegistrableDomainVectorHandlerBox) -> UInt64 {
        let id = lastID.add(1, ordering: .relaxed).newValue
        boxes.withLock { $0[HandlerKey(owner: owner, id: id)] = box }
        return id
    }

    // Called on the main run loop, where the C++ made the handler and called it.
    func call(owner: UInt64, _ id: UInt64, _ domains: consuming WebKit.RegistrableDomainVector) {
        guard let box = boxes.withLock({ $0.removeValue(forKey: HandlerKey(owner: owner, id: id)) }) else {
            preconditionFailure("A completion handler was called twice or never parked")
        }
        // Called with no lock held, by an entry the main run loop runs.
        unsafe box(consuming: domains) // U5(main run loop): the handler's queue
    }
}
