// Copyright (C) 2022 Igalia S.L.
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
// THIS SOFTWARE IS PROVIDED BY APPLE COMPUTER, INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE COMPUTER, INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import Synchronization
internal import WebKit_Internal
internal import wtf

private struct NotificationCapabilities: OptionSet, Sendable {
    let rawValue: UInt16

    static let actionIcons = NotificationCapabilities(rawValue: 1 << 0)
    static let actions = NotificationCapabilities(rawValue: 1 << 1)
    static let body = NotificationCapabilities(rawValue: 1 << 2)
    static let bodyHyperlinks = NotificationCapabilities(rawValue: 1 << 3)
    static let bodyImages = NotificationCapabilities(rawValue: 1 << 4)
    static let bodyMarkup = NotificationCapabilities(rawValue: 1 << 5)
    static let iconMulti = NotificationCapabilities(rawValue: 1 << 6)
    static let iconStatic = NotificationCapabilities(rawValue: 1 << 7)
    static let persistence = NotificationCapabilities(rawValue: 1 << 8)
    static let sound = NotificationCapabilities(rawValue: 1 << 9)
}

private struct WTFStringKey: Hashable, Sendable {
    let isNull: Bool
    let codeUnits: [UInt16]

    init(_ string: WTF.String) {
        self.isNull = string.isNull()
        let count = Int(string.length())
        var units: [UInt16] = []
        units.reserveCapacity(count)
        for index in 0..<count {
            units.append(string.codeUnitAt(UInt32(index)))
        }
        self.codeUnits = units
    }

    init() {
        self.isNull = true
        self.codeUnits = []
    }

    var isEmpty: Bool {
        codeUnits.isEmpty
    }
}

private struct TrackedNotification: Sendable {
    var id: UInt32 = 0
    var portalID: Swift.String = ""
    var tag: WTFStringKey = WTFStringKey()
    var iconURL: WTFStringKey = WTFStringKey()
}

private struct IconCacheEntry: Sendable {
    var refCount: UInt32
    var path: [UInt8]
}

private struct NotificationServiceState: Sendable {
    var capabilities: NotificationCapabilities = []
    var notifications: [UInt64: TrackedNotification] = [:]
    var iconCache: [WTFStringKey: IconCacheEntry] = [:]

    mutating func addCapability(_ capability: Swift.String) {
        switch capability {
        case "action-icons":
            capabilities.insert(.actionIcons)
        case "actions":
            capabilities.insert(.actions)
        case "body":
            capabilities.insert(.body)
        case "body-hyperlinks":
            capabilities.insert(.bodyHyperlinks)
        case "body-images":
            capabilities.insert(.bodyImages)
        case "body-markup":
            capabilities.insert(.bodyMarkup)
        case "icon-multi":
            capabilities.insert(.iconMulti)
        case "icon-static":
            capabilities.insert(.iconStatic)
        case "persistence":
            capabilities.insert(.persistence)
        case "sound":
            capabilities.insert(.sound)
        default:
            break
        }
    }

    mutating func lookupCachedIconPath(_ iconURL: WTFStringKey) -> [UInt8]? {
        guard var entry = iconCache[iconURL] else {
            return nil
        }
        entry.refCount &+= 1
        iconCache[iconURL] = entry
        return entry.path
    }

    mutating func storeCachedIconPath(_ iconURL: WTFStringKey, path: [UInt8]) {
        guard !path.isEmpty else {
            return
        }
        iconCache[iconURL] = IconCacheEntry(refCount: 1, path: path)
    }

    mutating func unuseIcon(_ iconURL: WTFStringKey) -> Bool {
        guard var entry = iconCache[iconURL] else {
            return false
        }
        guard entry.refCount > 0, !entry.path.isEmpty else {
            return false
        }
        entry.refCount -= 1
        iconCache[iconURL] = entry
        return entry.refCount == 0
    }

    mutating func takeUnusedIconPaths(force: Bool) -> [[UInt8]] {
        var pathsToUnlink: [[UInt8]] = []
        var remaining: [WTFStringKey: IconCacheEntry] = [:]
        remaining.reserveCapacity(iconCache.count)

        for (url, entry) in iconCache {
            if entry.refCount == 0 || force {
                if !entry.path.isEmpty {
                    pathsToUnlink.append(entry.path)
                }
            } else {
                remaining[url] = entry
            }
        }

        iconCache = remaining
        return pathsToUnlink
    }

    mutating func takeNotificationByTag(_ tag: WTFStringKey) -> TrackedNotification {
        guard !tag.isEmpty else {
            return TrackedNotification()
        }

        for (key, value) in notifications where value.tag == tag {
            notifications.removeValue(forKey: key)
            return value
        }

        return TrackedNotification(tag: tag)
    }

    func findNotification(dbusID: UInt32) -> UInt64? {
        for (key, value) in notifications where value.id == dbusID {
            return key
        }
        return nil
    }

    func findNotification(portalID: Swift.String) -> UInt64? {
        for (key, value) in notifications where value.portalID == portalID {
            return key
        }
        return nil
    }

    mutating func removeNotificationAndUnuseIcon(_ webNotificationID: UInt64) -> Bool {
        guard let notification = notifications.removeValue(forKey: webNotificationID) else {
            return false
        }
        guard !notification.iconURL.isEmpty else {
            return false
        }
        return unuseIcon(notification.iconURL)
    }
}

private let notificationServiceState = Mutex(NotificationServiceState())

@_expose(Cxx)
@used
func notificationServiceAddCapability(_ capability: consuming WTF.String) {
    let capabilityString = capability.description
    notificationServiceState.withLock { state in
        state.addCapability(capabilityString)
    }
}

@_expose(Cxx)
@used
func notificationServiceLookupCachedIconPath(_ iconURL: consuming WTF.String) -> WebKit.NotificationPathBytes {
    let urlKey = WTFStringKey(iconURL)
    let cachedPath = notificationServiceState.withLock { state in
        state.lookupCachedIconPath(urlKey)
    }
    var result = WebKit.NotificationPathBytes()
    if let cachedPath {
        for byte in cachedPath {
            result.append(consuming: byte)
        }
    }
    return result
}

@_expose(Cxx)
@used
func notificationServiceStoreCachedIconPath(
    _ iconURL: consuming WTF.String,
    _ path: consuming WebKit.NotificationPathBytes
) {
    let urlKey = WTFStringKey(iconURL)
    var pathBytes: [UInt8] = []
    pathBytes.reserveCapacity(path.size())
    for index in 0..<path.size() {
        pathBytes.append(path[index])
    }
    notificationServiceState.withLock { state in
        state.storeCachedIconPath(urlKey, path: pathBytes)
    }
}

@_expose(Cxx)
@used
func notificationServiceTakeUnusedIconPaths(_ force: Bool) -> WebKit.NotificationPathVector {
    let paths = notificationServiceState.withLock { state in
        state.takeUnusedIconPaths(force: force)
    }
    var result = WebKit.NotificationPathVector()
    for path in paths {
        var bytes = WebKit.NotificationPathBytes()
        for byte in path {
            bytes.append(consuming: byte)
        }
        result.append(consuming: bytes)
    }
    return result
}

@_expose(Cxx)
@used
func notificationServicePrepareShow(
    _ webNotificationID: UInt64,
    _ tag: consuming WTF.String,
    _ iconURL: consuming WTF.String,
    _ isPersistent: Bool,
    _ usePortal: Bool
) -> WebKit.NotificationShowPlan {
    let tagKey = WTFStringKey(tag)
    let iconURLKey = WTFStringKey(iconURL)
    let portalUUID = usePortal ? WTF.UUID.createVersion4().toString() : WTF.String()
    let portalIDString = portalUUID.description

    let (replaceID, flags) = notificationServiceState.withLock { state -> (UInt32, UInt8) in
        var entry = state.takeNotificationByTag(tagKey)
        entry.iconURL = iconURLKey
        if usePortal {
            entry.portalID = portalIDString
        }
        state.notifications[webNotificationID] = entry

        var flags: UInt8 = 0
        if state.capabilities.contains(.actions) {
            flags |= 1 << 0
        }
        if state.capabilities.contains(.persistence) && isPersistent {
            flags |= 1 << 1
        }
        if state.capabilities.contains(.iconStatic) {
            flags |= 1 << 2
        }
        if state.capabilities.contains(.body) {
            flags |= 1 << 3
        }
        return (entry.id, flags)
    }

    var plan = WebKit.NotificationShowPlan()
    plan.replaceID = replaceID
    plan.portalID = portalUUID
    plan.flags = flags
    return plan
}

@_expose(Cxx)
@used
func notificationServiceSetNotificationID(_ webNotificationID: UInt64, _ dbusID: UInt32) {
    notificationServiceState.withLock { state in
        if var entry = state.notifications[webNotificationID] {
            entry.id = dbusID
            state.notifications[webNotificationID] = entry
        }
    }
}

@_expose(Cxx)
@used
func notificationServicePortalID(_ webNotificationID: UInt64) -> WTF.String {
    let portalID = notificationServiceState.withLock { state -> String? in
        guard let entry = state.notifications[webNotificationID], !entry.portalID.isEmpty else {
            return nil
        }
        return entry.portalID
    }
    if let portalID {
        return WTF.String(fromUTF8: portalID)
    }
    return WTF.String()
}

@_expose(Cxx)
@used
func notificationServiceDBusID(_ webNotificationID: UInt64) -> UInt32 {
    notificationServiceState.withLock { state in
        state.notifications[webNotificationID]?.id ?? 0
    }
}

@_expose(Cxx)
@used
func notificationServiceFindByID(_ dbusID: UInt32) -> UInt64 {
    notificationServiceState.withLock { state in
        state.findNotification(dbusID: dbusID) ?? 0
    }
}

@_expose(Cxx)
@used
func notificationServiceFindByPortalID(_ portalID: consuming WTF.String) -> UInt64 {
    let portalIDString = portalID.description
    return notificationServiceState.withLock { state in
        state.findNotification(portalID: portalIDString) ?? 0
    }
}

@_expose(Cxx)
@used
func notificationServiceDidClose(_ webNotificationID: UInt64) -> Bool {
    notificationServiceState.withLock { state in
        state.removeNotificationAndUnuseIcon(webNotificationID)
    }
}
