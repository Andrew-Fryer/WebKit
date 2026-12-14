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

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

#if !canImport(Darwin)
extension WebKit.InspectorStorageAgentSupport.CookiesCompletionHandler: CxxConsumingCompletionHandler {
    typealias Argument = WebKit.InspectorStorageAgentSupport.CookieVector
}
#endif

private struct CookieKey: Hashable {
    let cookie: WebCore.Cookie

    static func == (lhs: Self, rhs: Self) -> Bool {
        lhs.cookie == rhs.cookie
    }

    func hash(into hasher: inout Swift.Hasher) {
        hasher.combine(cookie.hash())
    }
}

@available(*, unavailable)
extension CookieKey: Sendable {}

private final class ProcessFramesEntry {
    let process: WebKit.WebProcessProxy
    var frameIDs = WebKit.InspectorStorageAgentSupport.FrameIDVector()
    var sites = Set<Swift.String>()

    init(process: WebKit.WebProcessProxy) {
        self.process = process
    }
}

@available(*, unavailable)
extension ProcessFramesEntry: Sendable {}

private final class FetchCookiesState {
    var remainingReplies: Int
    var orderedCookies: [WebCore.Cookie] = []
    var seenCookies = Set<CookieKey>()
    let cookieStore: API.HTTPCookieStore
    let completion: ([WebCore.Cookie]) -> Void

    init(
        remainingReplies: Int,
        cookieStore: API.HTTPCookieStore,
        completion: @escaping ([WebCore.Cookie]) -> Void
    ) {
        self.remainingReplies = remainingReplies
        self.cookieStore = cookieStore
        self.completion = completion
    }
}

@available(*, unavailable)
extension FetchCookiesState: Sendable {}

private func sameSiteToProtocolString(_ policy: WebCore.Cookie.SameSitePolicy) -> WTF.String {
    switch policy {
    case .None:
        return WTF.String("None")
    case .Lax:
        return WTF.String("Lax")
    case .Strict:
        return WTF.String("Strict")
    @unknown default:
        assertionFailure("Unexpected WebCore.Cookie.SameSitePolicy")
        return WTF.String("None")
    }
}

private func sameSiteFromProtocolString(_ sameSite: WTF.String) -> WebCore.Cookie.SameSitePolicy {
    if sameSite == WTF.String("Strict") {
        return .Strict
    }
    if sameSite == WTF.String("Lax") {
        return .Lax
    }
    return .None
}

private func appendCookieObject(_ cookie: WebCore.Cookie, to array: WTF.JSONImpl.Array) {
    let objectRef = WTF.JSONImpl.Object.create()
    let object = objectRef.get()
    object.setString(WTF.String("name"), cookie.name)
    object.setString(WTF.String("value"), cookie.value)
    object.setString(WTF.String("domain"), cookie.domain)
    object.setString(WTF.String("path"), cookie.path)
    object.setDouble(WTF.String("expires"), Optional(fromCxx: cookie.expires) ?? 0.0)
    object.setBoolean(WTF.String("session"), cookie.session)
    object.setBoolean(WTF.String("httpOnly"), cookie.httpOnly)
    object.setBoolean(WTF.String("secure"), cookie.secure)
    object.setString(WTF.String("sameSite"), sameSiteToProtocolString(cookie.sameSite))

    if !cookie.partitionKey.isEmpty() {
        object.setString(WTF.String("partitionKey"), cookie.partitionKey)
    }

    WebKit.InspectorStorageAgentSupport.appendJSONObject(array, object)
}

private func validatePartitionDescriptor(_ partition: WTF.JSONImpl.Object?) -> WTF.String {
    guard let partition else {
        return WTF.String()
    }

    if partition.getString(WTF.String("type")).description != "context" {
        return WTF.String("Invalid partition descriptor")
    }

    return WTF.String()
}

private func makePartitionKey(_ page: WebKit.WebPageProxy) -> WebKit.InspectorStorageAgentSupport.RefPtrJSONObject {
    let partitionKeyRef = WTF.JSONImpl.Object.create()
    let partitionKey = partitionKeyRef.get()

    let sourceOrigin = WebKit.InspectorStorageAgentSupport.pageSourceOrigin(page)
    if !sourceOrigin.isEmpty() {
        partitionKey.setString(WTF.String("sourceOrigin"), sourceOrigin)
    }

    return WebKit.InspectorStorageAgentSupport.makeRefPtrJSONObject(partitionKey)
}

private func filterAppBoundCookies(
    _ cookieStore: API.HTTPCookieStore,
    cookies: [WebCore.Cookie],
    completion: @escaping ([WebCore.Cookie]) -> Void
) {
    var vector = WebKit.InspectorStorageAgentSupport.CookieVector()
    vector.reserveInitialCapacity(cookies.count)
    for cookie in cookies {
        vector.append(consuming: cookie)
    }

    // Like API::HTTPCookieStore::cookies, hide cookies outside the app-bound domains.
    cookieStore.filterAppBoundCookies(
        consuming: vector,
        consuming: .init { filteredCookies in
            var result: [WebCore.Cookie] = []
            result.reserveCapacity(filteredCookies.size())
            for index in 0..<filteredCookies.size() {
                result.append(filteredCookies[index])
            }
            completion(result)
        }
    )
}

// Returns, for each frame, the cookies its document would send to its own URL and to each of its cached same-site
// subresources' URLs, the lookup Page.getCookies does without Site Isolation. Under Site Isolation a single web process can't reach
// every frame, so ask each process that hosts frames of the page for its own frames' cookies, the same fan-out
// ProxyingPageAgent::getResourceTree uses.
private func fetchCookiesAccessibleToInspectedPage(
    _ page: WebKit.WebPageProxy,
    completion: @escaping ([WebCore.Cookie]) -> Void
) {
    guard let mainFrame = page.mainFrame() else {
        completion([])
        return
    }

    var entriesByProcessID: [UInt64: ProcessFramesEntry] = [:]
    var orderedEntries: [ProcessFramesEntry] = []

    var currentFrame: WebKit.WebFrameProxy? = mainFrame
    while let frame = currentFrame {
        // Only frames with a page identifier in their hosting process can be queried.
        if Optional(fromCxx: frame.webPageIDInCurrentProcess()) != nil {
            let process = WebKit.InspectorStorageAgentSupport.frameProcess(frame).get()
            let processID = process.coreProcessIdentifier().toUInt64()
            let entry: ProcessFramesEntry
            if let existing = entriesByProcessID[processID] {
                entry = existing
            } else {
                entry = ProcessFramesEntry(process: process)
                entriesByProcessID[processID] = entry
                orderedEntries.append(entry)
            }

            entry.frameIDs.append(consuming: frame.frameID())
            let site = WebKit.InspectorStorageAgentSupport.frameRegistrableDomain(frame)
            if !site.isEmpty() {
                entry.sites.insert(site.description)
            }
        }
        currentFrame = WebKit.InspectorStorageAgentSupport.nextFrame(frame).get()
    }

    guard let cookieStore = WebKit.InspectorStorageAgentSupport.cookieStoreForPage(page).get() else {
        completion([])
        return
    }

    if orderedEntries.isEmpty {
        filterAppBoundCookies(cookieStore, cookies: [], completion: completion)
        return
    }

    let state = FetchCookiesState(
        remainingReplies: orderedEntries.count,
        cookieStore: cookieStore,
        completion: completion
    )

    for entry in orderedEntries {
        let sites = entry.sites
        WebKit.InspectorStorageAgentSupport.sendGetFrameCookies(
            page,
            entry.process,
            consuming: entry.frameIDs,
            consuming: .init { frameCookies in
                for index in 0..<frameCookies.size() {
                    let cookie = frameCookies[index]
                    // The reply comes from a WebContent process, which isn't trusted. A process only looks up URLs on its own
                    // frames' sites, so drop malformed cookies and cookies for any other site: deleteCookies acts on this list.
                    if cookie.isNull() {
                        continue
                    }

                    let domainUnits = cookie.domain.utf16Units
                    let hostDomain: WTF.String
                    if domainUnits.first == 0x2E {
                        hostDomain = WTF.String(utf16Units: Array(domainUnits.dropFirst()))
                    } else {
                        hostDomain = cookie.domain
                    }

                    let cookieSite = WebKit.InspectorStorageAgentSupport.registrableDomainForHost(hostDomain)
                    if !sites.contains(cookieSite.description) {
                        continue
                    }

                    if state.seenCookies.insert(CookieKey(cookie: cookie)).inserted {
                        state.orderedCookies.append(cookie)
                    }
                }

                state.remainingReplies -= 1
                if state.remainingReplies == 0 {
                    filterAppBoundCookies(
                        state.cookieStore,
                        cookies: state.orderedCookies,
                        completion: state.completion
                    )
                }
            }
        )
    }
}

private func deleteCookiesSequentially(
    store: API.HTTPCookieStore,
    cookies: [WebCore.Cookie],
    index: Int,
    partitionKey: WebKit.InspectorStorageAgentSupport.RefPtrJSONObject,
    callback: WebKit.InspectorStorageAgentCallback
) {
    if index >= cookies.count {
        if let partitionKeyObject = partitionKey.get() {
            callback.sendSuccess(nil, partitionKeyObject)
        }
        return
    }

    let cookieToDelete = cookies[index]
    store.deleteCookie(
        cookieToDelete,
        consuming: .init {
            deleteCookiesSequentially(
                store: store,
                cookies: cookies,
                index: index + 1,
                partitionKey: partitionKey,
                callback: callback
            )
        }
    )
}

@_expose(Cxx)
@used
func inspectorStorageAgentGetCookies(
    _ page: WebKit.WebPageProxy,
    _ filter: WTF.JSONImpl.Object?,
    _ partition: WTF.JSONImpl.Object?,
    _ callback: WebKit.InspectorStorageAgentCallback
) {
    let partitionError = validatePartitionDescriptor(partition)
    if !partitionError.isEmpty() {
        callback.sendFailure(partitionError)
        return
    }

    let partitionKey = makePartitionKey(page)
    let parsedFilter = cookieFilterFromProtocol(filter)

    fetchCookiesAccessibleToInspectedPage(page) { cookiesList in
        let cookiesArrayRef = WTF.JSONImpl.Array.create()
        let cookiesArray = cookiesArrayRef.get()
        for cookie in cookiesList where cookieFilterMatches(parsedFilter, cookie) {
            appendCookieObject(cookie, to: cookiesArray)
        }
        if let partitionKeyObject = partitionKey.get() {
            callback.sendSuccess(cookiesArray, partitionKeyObject)
        }
    }
}

@_expose(Cxx)
@used
func inspectorStorageAgentSetCookie(
    _ page: WebKit.WebPageProxy,
    _ cookie: WTF.JSONImpl.Object,
    _ partition: WTF.JSONImpl.Object?,
    _ callback: WebKit.InspectorStorageAgentCallback
) {
    let partitionError = validatePartitionDescriptor(partition)
    if !partitionError.isEmpty() {
        callback.sendFailure(partitionError)
        return
    }

    guard let cookieStore = WebKit.InspectorStorageAgentSupport.cookieStoreForPage(page).get() else {
        callback.sendFailure(WTF.String("Invalid partition descriptor"))
        return
    }

    let name = cookie.getString(WTF.String("name"))
    let value = cookie.getString(WTF.String("value"))
    let domain = cookie.getString(WTF.String("domain"))
    if name.isEmpty() || domain.isEmpty() {
        callback.sendFailure(WTF.String("Cookie must have a name and a domain"))
        return
    }

    var webCoreCookie = WebCore.Cookie()
    webCoreCookie.name = name
    webCoreCookie.value = value
    webCoreCookie.domain = domain
    webCoreCookie.path = cookie.getString(WTF.String("path"))
    webCoreCookie.secure = Optional(fromCxx: cookie.getBoolean(WTF.String("secure"))) ?? false
    webCoreCookie.httpOnly = Optional(fromCxx: cookie.getBoolean(WTF.String("httpOnly"))) ?? false
    webCoreCookie.session = Optional(fromCxx: cookie.getBoolean(WTF.String("session"))) ?? false
    // A session cookie has no expiry, but getCookies must emit the required `expires` field, so it
    // serializes a session cookie's absent expiry as 0. Echoing that back must not set expires to 0
    // (the 1970 epoch, i.e. already expired). Treat session (and any non-positive timestamp) as "no
    // expiry", matching WI.Cookie's own `(!session && expires)` rule.
    if !webCoreCookie.session {
        if let expires = Optional(fromCxx: cookie.getDouble(WTF.String("expires"))), expires > 0 {
            webCoreCookie.expires = .init(expires)
        }
    }

    let sameSite = cookie.getString(WTF.String("sameSite"))
    if !sameSite.isEmpty() {
        webCoreCookie.sameSite = sameSiteFromProtocolString(sameSite)
    }

    // Only partition when the caller asks; a synthesized key would break the set/get/delete round-trip.
    let explicitPartitionKey = cookie.getString(WTF.String("partitionKey"))
    if !explicitPartitionKey.isEmpty() {
        webCoreCookie.partitionKey = explicitPartitionKey
    }

    let resolvedPartitionKeyRef = WTF.JSONImpl.Object.create()
    let resolvedPartitionKeyObject = resolvedPartitionKeyRef.get()
    if !webCoreCookie.partitionKey.isEmpty() {
        resolvedPartitionKeyObject.setString(WTF.String("sourceOrigin"), webCoreCookie.partitionKey)
    }
    let resolvedPartitionKey = WebKit.InspectorStorageAgentSupport.makeRefPtrJSONObject(resolvedPartitionKeyObject)

    var cookiesToSet = WebKit.InspectorStorageAgentSupport.CookieVector()
    cookiesToSet.append(consuming: webCoreCookie)

    cookieStore.setCookies(
        consuming: cookiesToSet,
        consuming: .init {
            if let partitionKeyObject = resolvedPartitionKey.get() {
                callback.sendSuccess(nil, partitionKeyObject)
            }
        }
    )
}

@_expose(Cxx)
@used
func inspectorStorageAgentDeleteCookies(
    _ page: WebKit.WebPageProxy,
    _ filter: WTF.JSONImpl.Object?,
    _ partition: WTF.JSONImpl.Object?,
    _ callback: WebKit.InspectorStorageAgentCallback
) {
    // Require an explicit filter: an empty request would clear the entire store (matches BidiStorageAgent).
    guard let filter else {
        callback.sendFailure(WTF.String("A filter is required to delete cookies"))
        return
    }

    let partitionError = validatePartitionDescriptor(partition)
    if !partitionError.isEmpty() {
        callback.sendFailure(partitionError)
        return
    }

    guard let cookieStore = WebKit.InspectorStorageAgentSupport.cookieStoreForPage(page).get() else {
        callback.sendFailure(WTF.String("Invalid partition descriptor"))
        return
    }

    let partitionKey = makePartitionKey(page)
    let parsedFilter = cookieFilterFromProtocol(filter)

    // Only cookies the page's frames can access are candidates, so a delete never reaches a cookie the inspector didn't list.
    fetchCookiesAccessibleToInspectedPage(page) { fetchedCookies in
        let toDelete = fetchedCookies.filter { cookieFilterMatches(parsedFilter, $0) }
        if toDelete.isEmpty {
            if let partitionKeyObject = partitionKey.get() {
                callback.sendSuccess(nil, partitionKeyObject)
            }
            return
        }

        deleteCookiesSequentially(
            store: cookieStore,
            cookies: toDelete,
            index: 0,
            partitionKey: partitionKey,
            callback: callback
        )
    }
}
