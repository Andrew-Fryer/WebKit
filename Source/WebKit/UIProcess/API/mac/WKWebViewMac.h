/*
 * Copyright (C) 2019 Apple Inc. All rights reserved.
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

#import "WKWebViewInternal.h"

#if PLATFORM(MAC)

#import "WebViewImpl.h"
#import <WebCore/ScrollTypes.h>
#import <WebKit/_WKOverlayScrollbarStyle.h>
#import <wtf/SwiftBridging.h>

NS_HEADER_AUDIT_BEGIN(nullability, sendability)

@interface WKWebView (WKInternalMac)

- (nullable NSTextInputContext *)_web_superInputContext;
- (void)_web_superQuickLookWithEvent:(NSEvent *)event;
- (void)_web_superRemoveTrackingRect:(NSTrackingRectTag)tag;
- (void)_web_superSwipeWithEvent:(NSEvent *)event;
- (void)_web_superMagnifyWithEvent:(NSEvent *)event;
- (void)_web_superSmartMagnifyWithEvent:(NSEvent *)event;
- (void)_web_superDoCommandBySelector:(SEL)selector;
- (BOOL)_web_superPerformKeyEquivalent:(NSEvent *)event;
- (void)_web_superKeyDown:(NSEvent *)event;
- (nullable NSView *)_web_superHitTest:(NSPoint)point;

- (void)_web_prepareForImmediateActionAnimation;
- (void)_web_cancelImmediateActionAnimation;
- (void)_web_completeImmediateActionAnimation;

- (void)_web_dismissContentRelativeChildWindows;
- (void)_web_dismissContentRelativeChildWindowsWithAnimation:(BOOL)animate;
- (void)_web_editorStateDidChange;

- (void)_web_gestureEventWasNotHandledByWebCore:(NSEvent *)event;
- (void)_web_magnificationGestureEventWasNotHandledByWebCoreWithPhase:(NSEventPhase)phase magnification:(CGFloat)magnification locationInWindow:(NSPoint)locationInWindow;

#if ENABLE(DRAG_SUPPORT)
- (WKDragDestinationAction)_web_dragDestinationActionForDraggingInfo:(id <NSDraggingInfo>)draggingInfo;
- (void)_web_didPerformDragOperation:(BOOL)handled;
#if ENABLE(DRAG_SOURCE_CUSTOMIZATION)
- (NSDragOperation)_web_dragSourceOperationMaskForDraggingContext:(NSDraggingContext)context defaultMask:(NSDragOperation)defaultMask;
- (void)_web_draggingSession:(NSDraggingSession *)session willBeginAtPoint:(NSPoint)point;
- (void)_web_draggingSession:(NSDraggingSession *)session endedAtPoint:(NSPoint)point operation:(NSDragOperation)operation;
#endif
#endif

#if HAVE(TOUCH_BAR)
- (void)_web_didAddMediaControlsManager:(nullable id)controlsManager;
- (void)_web_didRemoveMediaControlsManager;
#endif

- (void)_takeFindStringFromSelectionInternal:(nullable id)sender;

- (void)_resetSecureInputState;

- (BOOL)providesWritingToolsContextMenu;

@end

NS_HEADER_AUDIT_END(nullability, sendability)

// FIXME: Move these to Swift when WKWebView's instance variables are declared in Swift and Swift can implement a method with a C++ type in its selector.
@interface WKWebView (WKInternalMacCxx)

- (id)_web_immediateActionAnimationControllerForHitTestResultInternal:(API::HitTestResult * _Nonnull)hitTestResult withType:(uint32_t)type userData:(API::Object * _Nullable)userData;

- (void)_web_didChangeContentSize:(NSSize)newSize;

#if ENABLE(DRAG_SUPPORT) && ENABLE(DRAG_SOURCE_CUSTOMIZATION)
- (void)_web_draggingItemsForDraggingItem:(NSDraggingItem *)draggingItem atLocation:(NSPoint)viewLocation completionHandler:(void (^ _Nonnull)(NSArray<NSDraggingItem *> * _Nullable draggingItems))completionHandler;
#endif

- (BOOL)_web_hasActiveIntelligenceTextEffects;
- (void)_web_suppressContentRelativeChildViews;
- (void)_web_restoreContentRelativeChildViews;

// FIXME: Move these to Swift when WKWebView's `_textFinderClient` instance variable is declared in Swift.
- (WKTextFinderClient * _Nonnull)_ensureTextFinderClient;
- (void)_clearTextFinderClient __attribute__((objc_direct));

// FIXME: Remove these when WKWebView's instance variables are declared in Swift.
#if HAVE(NSWINDOW_SNAPSHOT_READINESS_HANDLER)
- (BOOL)_hasWindowSnapshotReadinessHandler __attribute__((objc_direct));
- (void)_setWindowSnapshotReadinessHandler:(void (^ _Nullable)(void))handler __attribute__((objc_direct));
#endif
- (void)_recalculateViewportSizesForCurrentViewportInsets __attribute__((objc_direct));
// FIXME: Move this to Swift when Swift can suppress a deprecation warning at one call.
- (nullable id)_web_superAccessibilityAttributeValue:(NSString *)attribute;
#if ENABLE(MULTI_REPRESENTATION_HEIC)
- (BOOL)_multiRepresentationHEICInsertionEnabledForSwift;
#endif
#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
- (BOOL)_preferSolidColorHardPocketRequestedByClient __attribute__((objc_direct));
#endif
- (BOOL)_storedUsePlatformFindUI __attribute__((objc_direct));
- (void)_setStoredUsePlatformFindUI:(BOOL)usePlatformFindUI __attribute__((objc_direct));
- (nullable NSColor *)_storedOverrideTopScrollEdgeEffectColor __attribute__((objc_direct));
- (void)_setStoredOverrideTopScrollEdgeEffectColor:(nullable NSColor *)color __attribute__((objc_direct));

@end

// FIXME: Move this to Swift when Swift can read _WKFrameHandle's `_frameHandle` instance variable.
WebKit::WebFrameProxy * WTF_NULLABLE webFrameProxyForFrameHandle(_WKFrameHandle * WTF_NONNULL) SWIFT_RETURNS_RETAINED;

#endif // PLATFORM(MAC)
