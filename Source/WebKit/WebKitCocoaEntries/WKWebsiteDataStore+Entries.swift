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

// This module is built without C++ interoperability, so an Objective-C exception raised here unwinds to the caller's
// @catch. Each member checks its arguments as the Objective-C did, raises on a bad one, and passes a valid one to the
// WKValidatedEntries category, which WebKit's Swift implements.
//
// FIXME: Swift with C++ interoperability traps instead of passing an Objective-C exception on.

internal import Foundation
internal import ObjectiveC
internal import Synchronization
internal import WebKitCocoaEntriesHeaders

private func raise(_ name: NSExceptionName, _ reason: String) -> Never {
    NSException(name: name, reason: reason, userInfo: nil).raise()
    fatalError("NSException.raise returned")
}

@objc(WKIdentifierChecking)
@implementation
extension WKWebsiteDataStore {
    // `dataStoreForIdentifier:` itself stays in WKWebsiteDataStore.mm: Swift imports it as `init(forIdentifier:)`, which cannot
    // return the shared store, so the Objective-C calls this and then the validated body.
    // FIXME: Implement dataStoreForIdentifier: here when a Swift initializer can return an existing object.
    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    nonisolated class func _checkedIdentifier(_ identifier: UUID!) -> UUID {
        guard let identifier else {
            raise(.invalidArgumentException, "Identifier is nil")
        }
        let uuidString = identifier.uuidString
        if uuidString == "00000000-0000-0000-0000-000000000000" || uuidString == "00000000-0000-0000-0000-000000000001" {
            raise(.invalidArgumentException, "Identifier (\(uuidString)) is invalid for data store")
        }
        return identifier
    }
}

@objc(WKPrivateOriginRenaming)
@implementation
extension WKWebsiteDataStore {
    // Declared nonnull, but callers pass nil, which the Objective-C passed on as an empty URL.
    // swift-format-ignore: NoLeadingUnderscores, NeverUseImplicitlyUnwrappedOptionals
    nonisolated func _renameOrigin(
        _ oldName: Foundation.URL!,
        to newName: Foundation.URL!,
        forDataOfTypes dataTypes: Set<String>,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        if dataTypes.isEmpty {
            return completionHandler()
        }
        // Compared as NSSet elements (isEqual:, literal UTF-16), as the Objective-C did: a Set<String> compares by canonical
        // equivalence, which would accept a name such as "W\u{212A}WebsiteDataTypeLocalStorage" that the Objective-C raised for.
        let supportedTypes: Set<AnyHashable> = [WKWebsiteDataTypeLocalStorage, WKWebsiteDataTypeIndexedDBDatabases]
        if !(dataTypes as NSSet).isSubset(of: supportedTypes) {
            raise(
                .invalidArgumentException,
                "_renameOrigin can only be called with WKWebsiteDataTypeLocalStorage and WKWebsiteDataTypeIndexedDBDatabases right now."
            )
        }
        _renameValidatedOrigin(oldName, to: newName, forDataOfTypes: dataTypes, completionHandler: completionHandler)
    }
}

// The checks of CompletionHandlerCallChecker (CompletionHandlerCallChecker.mm), made here so that the exceptions reach the
// delegate that calls or releases the block.
private final class CompletionHandlerCallChecker: Sendable {
    private let delegateMethod: String
    private let duplicateCallRaises: Bool
    private let didCallCompletionHandler = Atomic<Bool>(false)

    init(_ delegate: AnyObject, _ selector: Selector, duplicateCallRaises: Bool) {
        let delegateClass: AnyClass = Self.classImplementing(selector, from: object_getClass(delegate) ?? type(of: delegate))
        let prefix = class_isMetaClass(delegateClass) ? "+" : "-"
        delegateMethod = "\(prefix)[\(NSStringFromClass(delegateClass)) \(NSStringFromSelector(selector))]"
        self.duplicateCallRaises = duplicateCallRaises
    }

    // As CompletionHandlerCallChecker::classImplementingDelegateMethod. The Method pointers are only compared, never read.
    private static func classImplementing(_ selector: Selector, from delegateClass: AnyClass) -> AnyClass {
        let delegateMethod = unsafe class_getInstanceMethod(delegateClass, selector)
        var result: AnyClass = delegateClass
        while let superclass = class_getSuperclass(result), unsafe class_getInstanceMethod(superclass, selector) == delegateMethod {
            result = superclass
        }
        return result
    }

    deinit {
        if didCallCompletionHandler.load(ordering: .relaxed) {
            return
        }
        raise(.internalInconsistencyException, "Completion handler passed to \(delegateMethod) was not called")
    }

    // Returns false when the block was called before.
    func callCompletionHandler() -> Bool {
        if !didCallCompletionHandler.exchange(true, ordering: .relaxed) {
            return true
        }
        if duplicateCallRaises {
            raise(.internalInconsistencyException, "Completion handler passed to \(delegateMethod) was called more than once")
        }
        return false
    }
}

@objc(WKCheckedDelegateCompletionHandlers)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    @objc(_delegate:didReceiveAuthenticationChallenge:duplicateCallRaises:completionHandler:)
    nonisolated class func _delegate(
        _ delegate: any _WKWebsiteDataStoreDelegate,
        didReceive challenge: URLAuthenticationChallenge,
        duplicateCallRaises: Bool,
        completionHandler: @escaping @Sendable (URLSession.AuthChallengeDisposition, URLCredential?) -> Void
    ) {
        let checker = CompletionHandlerCallChecker(
            delegate,
            #selector((any _WKWebsiteDataStoreDelegate).didReceive(_:completionHandler:)),
            duplicateCallRaises: duplicateCallRaises
        )
        delegate.didReceive?(challenge) { disposition, credential in
            guard checker.callCompletionHandler() else {
                return
            }
            switch disposition {
            case .useCredential, .performDefaultHandling, .cancelAuthenticationChallenge, .rejectProtectionSpace:
                completionHandler(disposition, credential)
            @unknown default:
                raise(.invalidArgumentException, "Invalid NSURLSessionAuthChallengeDisposition (\(disposition.rawValue))")
            }
        }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _delegate(
        _ delegate: any _WKWebsiteDataStoreDelegate,
        webCryptoMasterKeyWithDuplicateCallRaises duplicateCallRaises: Bool,
        completionHandler: @escaping @Sendable (Data?) -> Void
    ) {
        let checker = CompletionHandlerCallChecker(
            delegate,
            #selector((any _WKWebsiteDataStoreDelegate).webCryptoMasterKey(_:)),
            duplicateCallRaises: duplicateCallRaises
        )
        delegate.webCryptoMasterKey? { result in
            guard checker.callCompletionHandler() else {
                return
            }
            completionHandler(result)
        }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated func _delegate(
        _ delegate: any _WKWebsiteDataStoreDelegate,
        openWindow url: URL?,
        fromServiceWorkerOrigin serviceWorkerOrigin: WKSecurityOrigin,
        duplicateCallRaises: Bool,
        completionHandler: @escaping @Sendable (WKWebView?) -> Void
    ) {
        let checker = CompletionHandlerCallChecker(
            delegate,
            #selector((any _WKWebsiteDataStoreDelegate).websiteDataStore(_:openWindow:fromServiceWorkerOrigin:completionHandler:)),
            duplicateCallRaises: duplicateCallRaises
        )
        delegate.websiteDataStore?(self, openWindow: url, fromServiceWorkerOrigin: serviceWorkerOrigin) { newWebView in
            guard checker.callCompletionHandler() else {
                return
            }
            completionHandler(newWebView)
        }
    }
}

@objc(WKCheckedDelegateRequests)
@implementation
extension WKWebsiteDataStore {
    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _delegate(
        _ delegate: any _WKWebsiteDataStoreDelegate,
        requestBackgroundFetchPermission topOrigin: URL?,
        frameOrigin: URL?,
        duplicateCallRaises: Bool,
        completionHandler: @escaping (Bool) -> Void
    ) {
        let checker = CompletionHandlerCallChecker(
            delegate,
            #selector((any _WKWebsiteDataStoreDelegate).requestBackgroundFetchPermission(_:frameOrigin:decisionHandler:)),
            duplicateCallRaises: duplicateCallRaises
        )
        delegate.requestBackgroundFetchPermission?(topOrigin, frameOrigin: frameOrigin) { isGranted in
            guard checker.callCompletionHandler() else {
                return
            }
            completionHandler(isGranted)
        }
    }

    // swift-format-ignore: NoLeadingUnderscores
    nonisolated class func _delegate(
        _ delegate: any _WKWebsiteDataStoreDelegate,
        requestStorageSpace topOrigin: URL?,
        frameOrigin: URL?,
        quota: Int,
        currentSize: Int,
        spaceRequired: Int,
        duplicateCallRaises: Bool,
        completionHandler: @escaping (UInt64, Bool) -> Void
    ) {
        let checker = CompletionHandlerCallChecker(
            delegate,
            #selector(
                (any _WKWebsiteDataStoreDelegate).requestStorageSpace(_:frameOrigin:quota:currentSize:spaceRequired:decisionHandler:)
            ),
            duplicateCallRaises: duplicateCallRaises
        )
        delegate.requestStorageSpace?(
            topOrigin,
            frameOrigin: frameOrigin,
            quota: quota,
            currentSize: currentSize,
            spaceRequired: spaceRequired
        ) { quota in
            guard checker.callCompletionHandler() else {
                return
            }
            completionHandler(quota, true)
        }
    }
}
