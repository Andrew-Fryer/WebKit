// Copyright (C) 2014-2019 Apple Inc. All rights reserved.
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
import WebKit_Internal
import WebKit_Private.WKWebsiteDataStoreEntries
import wtf

// The members WebKitCocoaEntries calls once it has checked its arguments.
// Each member is nonisolated, as the Objective-C it replaces was; neither calls a main-actor declaration.

@objc(WKValidatedEntries)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _dataStore(forValidatedIdentifier identifier: UUID) -> WKWebsiteDataStore {
        // The caller has refused the empty and deleted values, so the identifier is valid.
        guard let uuid = Optional(fromCxx: WTF.UUID.fromNSUUID(identifier)) else {
            preconditionFailure("A validated identifier does not convert to a WTF::UUID")
        }
        let store = WebKit.WebsiteDataStore.dataStoreForIdentifier(uuid)
        return withExtendedLifetime(store) {
            guard let wrapper = store.ptr().wrapper() as? WKWebsiteDataStore else {
                preconditionFailure("The website data store's wrapper is not a WKWebsiteDataStore")
            }
            return wrapper
        }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _renameValidatedOrigin(
        _ oldName: URL?,
        to newName: URL?,
        forDataOfTypes dataTypes: Set<String>,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        let oldOrigin = WebCore.SecurityOriginData.fromURLWithoutStrictOpaqueness(WTF.URL(oldName as NSURL?))
        let newOrigin = WebCore.SecurityOriginData.fromURLWithoutStrictOpaqueness(WTF.URL(newName as NSURL?))
        _websiteDataStoreForSwift()
            .renameOriginInWebsiteData(
                consuming: oldOrigin,
                consuming: newOrigin,
                WebKit.toWebsiteDataTypes(Set<AnyHashable>(dataTypes)),
                consuming: WTF.VoidCompletionHandler { completionHandler() }
            )
    }
}
