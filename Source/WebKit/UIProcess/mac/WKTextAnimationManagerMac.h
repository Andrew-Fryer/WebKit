/*
 * Copyright (C) 2024 Apple Inc. All rights reserved.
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

#if ENABLE(WRITING_TOOLS) && PLATFORM(MAC)

#import <AppKit/AppKit.h>
#import <WebCore/TextAnimationTypes.h>
#import <pal/spi/cocoa/WritingToolsUISPI.h>
#import <wtf/RetainPtr.h>

@class WKWebView;

namespace WebKit {
class WebPageProxy;
}

NS_HEADER_AUDIT_BEGIN(nullability, sendability)

NS_SWIFT_UI_ACTOR
@interface WKTextAnimationManager : NSObject

- (instancetype)init NS_UNAVAILABLE;

- (instancetype)initWithWebView:(WKWebView *)webView;

- (void)addTextAnimationForAnimationID:(NSUUID *)uuid style:(WebCore::TextAnimationType)style runMode:(WebCore::TextAnimationRunMode)runMode unanimatedRangeID:(nullable NSUUID *)unanimatedRangeID;
- (void)removeTextAnimationForAnimationID:(NSUUID *)uuid;

- (void)hideTextAnimationView;

- (BOOL)hasActiveTextAnimationType;

- (void)suppressTextAnimationType;
- (void)restoreTextAnimationType;

@end

// FIXME: Type the previews when WebKit links WritingToolsUI.
@interface WKTextAnimationManager (WTTextPreviewAsyncSource)

- (void)textPreviewsForChunk:(_WTTextChunk *)chunk completion:(void (^ _Nullable)(NSArray * _Nullable previews))completion;
- (void)textPreviewForRect:(CGRect)rect completion:(void (^ _Nullable)(_WTTextPreview * _Nullable preview))completion;
- (void)updateIsTextVisible:(BOOL)isTextVisible forChunk:(_WTTextChunk *)chunk completion:(void (^ _Nullable)(void))completion;

@end

namespace WebKit {

// FIXME: Move these to Swift when WebKit links WritingToolsUI.
RetainPtr<_WTTextEffectView> createTextEffectView(WKTextAnimationManager *);
RetainPtr<_WTTextEffect> createTextEffect(WebCore::TextAnimationType, NSUUID *, _WTTextEffectView *);
void getTextPreviewsForTextAnimation(WebPageProxy&, const WTF::UUID&, void (^ _Nonnull)(NSArray * _Nullable));
void getTextPreviewForRect(WebPageProxy&, CGRect, void (^ _Nonnull)(_WTTextPreview * _Nullable));

} // namespace WebKit

NS_HEADER_AUDIT_END(nullability, sendability)

#endif // ENABLE(WRITING_TOOLS) && PLATFORM(MAC)
