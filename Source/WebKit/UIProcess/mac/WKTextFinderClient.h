/*
 * Copyright (C) 2015 Apple Inc. All rights reserved.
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

#import <wtf/Platform.h>

#if PLATFORM(MAC)

#import "WebFindOptions.h"
#import <AppKit/AppKit.h>
#import <wtf/Vector.h>

@class WKWebView;

namespace WebKit {
class WebPageProxy;
}

NS_HEADER_AUDIT_BEGIN(nullability, sendability)

// The NSTextFinder SPI it implements (findMatchesForString:relativeToMatch:findOptions:maxResults:resultCollector: and
// the rest) is declared on NSObject by <pal/spi/mac/NSTextFinderSPI.h>. AppKit may call it off the main thread.
@interface WKTextFinderClient : NSObject

- (instancetype)init NS_UNAVAILABLE;

- (instancetype)initWithWebView:(WKWebView *)webView usePlatformFindUI:(BOOL)usePlatformFindUI NS_SWIFT_UI_ACTOR;
- (void)willDestroyView:(NSView *)view;

@end

@class WKTextFinderMatch;

// The replies of the WebPageProxy's find clients (TextFinderFindClient), each match's rects as NSValues, and of the matches.
@interface WKTextFinderClient (TextFinderFindClient)

@property (nonatomic, readonly) BOOL hasPendingImageReply;

- (void)didFindStringMatchesWithRects:(NSArray<NSArray<NSValue *> *> *)rects didWrapAround:(BOOL)didWrapAround;
- (void)didFindSelectedMatchWithRects:(NSArray<NSValue *> *)rects didWrapAround:(BOOL)didWrapAround;
- (void)didGetImageForMatchResult:(NSImage *)image;

- (void)getImageForMatchResult:(WKTextFinderMatch *)findMatch completionHandler:(void (^)(NSImage * _Nullable generatedImage))completionHandler;

@end

@interface WKTextFinderMatch : NSObject

- (instancetype)init NS_UNAVAILABLE;
- (instancetype)initWithClient:(WKTextFinderClient *)client view:(nullable NSView *)view index:(unsigned)index rects:(NSArray *)rects representsSelection:(BOOL)representsSelection;

@property (nonatomic, readonly) unsigned index;
// The match found by stepping to the next or previous match. WebKit has already selected and revealed it,
// and its index doesn't refer to the results of finding all matches.
@property (nonatomic, readonly) BOOL representsSelection;

@end

namespace WebKit {

using TextFinderMatchIndices = Vector<uint32_t>;

// FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
void setTextFinderFindClients(WebPageProxy&, WKTextFinderClient * _Nullable);
void findStringForTextFinder(WebPageProxy&, NSString * _Nullable, uint16_t findOptions, unsigned maxMatchCount);
void findStringMatchesForTextFinder(WebPageProxy&, NSString * _Nullable, uint16_t findOptions, unsigned maxMatchCount);
void getSelectedTextForTextFinder(WebPageProxy&, void (^)(NSString *));

} // namespace WebKit

NS_HEADER_AUDIT_END(nullability, sendability)

#endif // PLATFORM(MAC)
