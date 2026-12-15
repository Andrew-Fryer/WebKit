/*
 * Copyright (C) 2016-2020 Apple Inc. All rights reserved.
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#import <WebKit/WKWebsiteDataStore.h>

@class WKSecurityOrigin;
@class WKWebView;
@protocol _WKWebsiteDataStoreDelegate;

NS_HEADER_AUDIT_BEGIN(nullability, sendability)

// FIXME: Swift with C++ interoperability traps instead of passing an Objective-C exception on.

@interface WKWebsiteDataStore (WKPrivateOriginRenaming)

- (void)_renameOrigin:(NSURL *)oldName to:(NSURL *)newName forDataOfTypes:(NSSet<NSString *> *)dataTypes completionHandler:(void (^)(void))completionHandler;

@end

@interface WKWebsiteDataStore (WKIdentifierChecking)

// Raises NSInvalidArgumentException for a nil, empty or deleted identifier, as +dataStoreForIdentifier: always has.
+ (NSUUID *)_checkedIdentifier:(nullable NSUUID *)identifier;

@end

@interface WKWebsiteDataStore (WKCheckedDelegateCompletionHandlers)

// Each messages the delegate with a block that raises NSInternalInconsistencyException when it is called more than once,
// if duplicateCallRaises, and when it is released without being called, as CompletionHandlerCallChecker does.
+ (void)_delegate:(id <_WKWebsiteDataStoreDelegate>)delegate didReceiveAuthenticationChallenge:(NSURLAuthenticationChallenge *)challenge duplicateCallRaises:(BOOL)duplicateCallRaises completionHandler:(void (^)(NSURLSessionAuthChallengeDisposition, NSURLCredential * _Nullable))completionHandler NS_SWIFT_NONISOLATED;
+ (void)_delegate:(id <_WKWebsiteDataStoreDelegate>)delegate webCryptoMasterKeyWithDuplicateCallRaises:(BOOL)duplicateCallRaises completionHandler:(void (^)(NSData * _Nullable))completionHandler NS_SWIFT_NONISOLATED;
- (void)_delegate:(id <_WKWebsiteDataStoreDelegate>)delegate openWindow:(nullable NSURL *)url fromServiceWorkerOrigin:(WKSecurityOrigin *)serviceWorkerOrigin duplicateCallRaises:(BOOL)duplicateCallRaises completionHandler:(void (^)(WKWebView * _Nullable))completionHandler NS_SWIFT_NONISOLATED;

@end

@interface WKWebsiteDataStore (WKValidatedEntries)

+ (WKWebsiteDataStore *)_dataStoreForValidatedIdentifier:(NSUUID *)identifier;
- (void)_renameValidatedOrigin:(nullable NSURL *)oldName to:(nullable NSURL *)newName forDataOfTypes:(NSSet<NSString *> *)dataTypes completionHandler:(void (^)(void))completionHandler NS_SWIFT_NONISOLATED;

@end

NS_HEADER_AUDIT_END(nullability, sendability)

NS_HEADER_AUDIT_BEGIN(nullability)

// As WKCheckedDelegateCompletionHandlers, for the two requests whose completion handlers own a C++ completion handler, which
// is not Sendable.
@interface WKWebsiteDataStore (WKCheckedDelegateRequests)

+ (void)_delegate:(id <_WKWebsiteDataStoreDelegate>)delegate requestBackgroundFetchPermission:(nullable NSURL *)topOrigin frameOrigin:(nullable NSURL *)frameOrigin duplicateCallRaises:(BOOL)duplicateCallRaises completionHandler:(void (^)(BOOL))completionHandler NS_SWIFT_NONISOLATED;
+ (void)_delegate:(id <_WKWebsiteDataStoreDelegate>)delegate requestStorageSpace:(nullable NSURL *)topOrigin frameOrigin:(nullable NSURL *)frameOrigin quota:(NSUInteger)quota currentSize:(NSUInteger)currentSize spaceRequired:(NSUInteger)spaceRequired duplicateCallRaises:(BOOL)duplicateCallRaises completionHandler:(void (^)(unsigned long long, BOOL))completionHandler NS_SWIFT_NONISOLATED;

@end

NS_HEADER_AUDIT_END(nullability)
