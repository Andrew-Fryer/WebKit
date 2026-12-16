/*
 * Copyright (C) 2015-2026 Apple Inc. All rights reserved.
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

#pragma once

#if PLATFORM(MAC)

#import "WebViewImpl.h"
#import <AppKit/AppKit.h>
#import <wtf/SwiftBridging.h>
#import <wtf/WeakPtr.h>

// We use a WKMouseTrackingObserver as tracking area owner instead of the WKWebView. This is because WKWebView
// gets an implicit tracking area when it is first responder and we only want to process mouse events from our
// tracking area. Otherwise, it would lead to duplicate mouse events (rdar://88025610).
NS_SWIFT_UI_ACTOR
@interface WKMouseTrackingObserver : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (instancetype _Nonnull)initWithWebView:(WKWebView * _Nonnull)webView;
@end

NS_SWIFT_UI_ACTOR
@interface WKAccessibilitySettingsObserver : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (instancetype _Nonnull)initWithWebView:(WKWebView * _Nonnull)webView;
@end

NS_SWIFT_UI_ACTOR
@interface WKWindowVisibilityObserver : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (instancetype _Nonnull)initWithWebView:(WKWebView * _Nonnull)webView;
- (void)startObserving:(NSWindow * _Nullable)window;
- (void)stopObserving;
- (void)enableObservingFontPanel;
- (void)startObservingFontPanel;
- (void)startObservingLookupDismissalIfNeeded;
@end

namespace WebKit {

// FIXME: Remove this when Swift can read and write an `unsafe_unretained` property without `unsafe`.
// FIXME: (rdar://191370661) Swift over-releases an Objective-C object an inline C++ function returns under thin LTO.
class SWIFT_PRIVATE_FILEID("WebKit/WebViewImpl+Menus.swift") NS_SWIFT_UI_ACTOR WebViewImplResponderChainLinks {
private:
    static RetainPtr<NSResponder> nextResponder(NSResponder *);
    static void setNextResponder(NSResponder *responder, NSResponder *next) { [responder setNextResponder:next]; }
};

} // namespace WebKit

__attribute__((objc_subclassing_restricted))
@interface WKFlippedView : NSView
@end

@interface WKPromisedAttachmentContext : NSObject {
@private
    RetainPtr<NSString> _fileName;
    RetainPtr<NSString> _attachmentIdentifier;
}

- (instancetype)initWithIdentifier:(NSString *)identifier fileName:(NSString *)fileName;

@property (nonatomic, readonly) NSString *fileName;
@property (nonatomic, readonly) NSString *attachmentIdentifier;

@end

#endif // PLATFORM(MAC)
