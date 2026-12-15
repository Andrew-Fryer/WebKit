// Copyright (C) 2014-2026 Apple Inc. All rights reserved.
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

import WebKit_Internal
import wtf

// The resource load statistics members of WebsiteDataStore.cpp that moved to Swift and have no C++
// body left. Each one forwards to the network process proxy for the store's session, as the C++ did, and answers on the
// main run loop when the network process replies. The members whose C++ body stays (the forwarders WKWebsiteDataStoreRef.cpp
// and WKWebsiteDataStore.mm call) have no Swift twin: Swift callers call the C++ member.
//
// Every entry is nonisolated and holds no main-actor state.

/// The registrable domain the statistics use for a URL, or nil for the URLs the C++ answered without asking the network
/// process: an empty URL and an about: URL.
private func statisticsDomain(_ url: WTF.URL) -> WebCore.RegistrableDomain? {
    if url.protocolIsAbout() || url.isEmpty() {
        return nil
    }
    return WebCore.RegistrableDomain(url)
}

extension WebKit.WebsiteDataStore {
    nonisolated func setSubframeUnderTopFrameDomain(
        subframe: WTF.URL,
        topFrame: WTF.URL,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        guard let subframeDomain = statisticsDomain(subframe), let topFrameDomain = statisticsDomain(topFrame) else {
            completion()
            return
        }
        networkProcessForSwift().ptr()
            .setSubframeUnderTopFrameDomain(
                sessionID(),
                subframeDomain,
                topFrameDomain,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setGrandfathered(
        url: WTF.URL,
        isGrandfathered: Bool,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        guard let urlDomain = statisticsDomain(url) else {
            completion()
            return
        }
        networkProcessForSwift().ptr()
            .setGrandfathered(
                sessionID(),
                urlDomain,
                isGrandfathered,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setSubresourceUnderTopFrameDomain(
        subresource: WTF.URL,
        topFrame: WTF.URL,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        guard let subresourceDomain = statisticsDomain(subresource), let topFrameDomain = statisticsDomain(topFrame) else {
            completion()
            return
        }
        networkProcessForSwift().ptr()
            .setSubresourceUnderTopFrameDomain(
                sessionID(),
                subresourceDomain,
                topFrameDomain,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setSubresourceUniqueRedirectTo(
        subresource: WTF.URL,
        redirectedTo: WTF.URL,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        guard let subresourceDomain = statisticsDomain(subresource), let redirectedToDomain = statisticsDomain(redirectedTo) else {
            completion()
            return
        }
        networkProcessForSwift().ptr()
            .setSubresourceUniqueRedirectTo(
                sessionID(),
                subresourceDomain,
                redirectedToDomain,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setSubresourceUniqueRedirectFrom(
        subresource: WTF.URL,
        redirectedFrom: WTF.URL,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        guard let subresourceDomain = statisticsDomain(subresource), let redirectedFromDomain = statisticsDomain(redirectedFrom) else {
            completion()
            return
        }
        networkProcessForSwift().ptr()
            .setSubresourceUniqueRedirectFrom(
                sessionID(),
                subresourceDomain,
                redirectedFromDomain,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setTopFrameUniqueRedirectTo(
        topFrame: WTF.URL,
        redirectedTo: WTF.URL,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        guard let topFrameDomain = statisticsDomain(topFrame), let redirectedToDomain = statisticsDomain(redirectedTo) else {
            completion()
            return
        }
        networkProcessForSwift().ptr()
            .setTopFrameUniqueRedirectTo(
                sessionID(),
                topFrameDomain,
                redirectedToDomain,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setTopFrameUniqueRedirectFrom(
        topFrame: WTF.URL,
        redirectedFrom: WTF.URL,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        guard let topFrameDomain = statisticsDomain(topFrame), let redirectedFromDomain = statisticsDomain(redirectedFrom) else {
            completion()
            return
        }
        networkProcessForSwift().ptr()
            .setTopFrameUniqueRedirectFrom(
                sessionID(),
                topFrameDomain,
                redirectedFromDomain,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setShouldClassifyResourcesBeforeDataRecordsRemoval(
        value: Bool,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        networkProcessForSwift().ptr()
            .setShouldClassifyResourcesBeforeDataRecordsRemoval(
                sessionID(),
                value,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setGrandfatheringTime(
        seconds: Double,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        networkProcessForSwift().ptr()
            .setGrandfatheringTime(
                sessionID(),
                WTF.Seconds(seconds),
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setMinimumTimeBetweenDataRecordsRemoval(
        seconds: Double,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        networkProcessForSwift().ptr()
            .setMinimumTimeBetweenDataRecordsRemoval(
                sessionID(),
                WTF.Seconds(seconds),
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setMaxStatisticsEntries(
        maximumEntryCount: Int,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        networkProcessForSwift().ptr()
            .setMaxStatisticsEntries(
                sessionID(),
                maximumEntryCount,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func setPruneEntriesDownTo(
        pruneTargetCount: Int,
        completion: @escaping @Sendable () -> Void
    ) {
        assert(WTF.isMainRunLoop())
        networkProcessForSwift().ptr()
            .setPruneEntriesDownTo(
                sessionID(),
                pruneTargetCount,
                consuming: .init(isolation: nil) { @Sendable in completion() }
            )
    }

    nonisolated func statisticsDatabaseHasAllTables(
        completion: @escaping @Sendable (Bool) -> Void
    ) {
        assert(WTF.isMainRunLoop())
        networkProcessForSwift().ptr()
            .statisticsDatabaseHasAllTables(
                sessionID(),

                consuming: .init(isolation: nil) { @Sendable (result: Bool) in completion(result) }
            )
    }
}
