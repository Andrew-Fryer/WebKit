/*
 * Copyright (C) 2024-2025 Apple Inc. All rights reserved.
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

#import "config.h"
#import "WKTextAnimationManagerMac.h"

#if ENABLE(WRITING_TOOLS) && PLATFORM(MAC)

#import "ImageOptions.h"
#import "WebPageProxy.h"
#import <WebCore/NativeImage.h>
#import <WebCore/TextIndicator.h>
#import <wtf/BlockPtr.h>

#import <pal/cocoa/WritingToolsUISoftLink.h>

@interface WKTextAnimationManager (WritingToolsUI) <_WTTextPreviewAsyncSource>
@end

@implementation WKTextAnimationManager (WritingToolsUI)
@end

namespace WebKit {

RetainPtr<_WTTextEffectView> createTextEffectView(WKTextAnimationManager *asyncSource)
{
    return adoptNS([PAL::alloc_WTTextEffectViewInstance() initWithAsyncSource:asyncSource]);
}

RetainPtr<_WTTextEffect> createTextEffect(WebCore::TextAnimationType style, NSUUID *uuid, _WTTextEffectView *effectView)
{
    RetainPtr chunk = adoptNS([PAL::alloc_WTTextChunkInstance() initChunkWithIdentifier:retainPtr(uuid.UUIDString).get()]);

    switch (style) {
    case WebCore::TextAnimationType::Initial:
        return adoptNS([PAL::alloc_WTSweepTextEffectInstance() initWithChunk:chunk.get() effectView:effectView]);
    case WebCore::TextAnimationType::Source:
        return adoptNS([PAL::alloc_WTReplaceSourceTextEffectInstance() initWithChunk:chunk.get() effectView:effectView]);
    case WebCore::TextAnimationType::Final:
        return adoptNS([PAL::alloc_WTReplaceDestinationTextEffectInstance() initWithChunk:chunk.get() effectView:effectView]);
    }

    ASSERT_NOT_REACHED();
    return nil;
}

void getTextPreviewsForTextAnimation(WebPageProxy& page, const WTF::UUID& uuid, void (^completionHandler)(NSArray *))
{
    page.getTextIndicatorForID(uuid, [completionHandler = makeBlockPtr(completionHandler)](RefPtr<WebCore::TextIndicator> textIndicator) {
        if (!textIndicator) {
            completionHandler(nil);
            return;
        }

        RefPtr snapshotImage = textIndicator->contentImage();
        if (!snapshotImage) {
            completionHandler(nil);
            return;
        }

        RetainPtr textPreviews = adoptNS([[NSMutableArray alloc] initWithCapacity:textIndicator->textRectsInBoundingRectCoordinates().size()]);
        RetainPtr snapshotPlatformImage = snapshotImage->platformImage();
        CGRect snapshotRectInBoundingRectCoordinates = textIndicator->textBoundingRectInRootViewCoordinates();

        for (auto textRectInSnapshotCoordinates : textIndicator->textRectsInBoundingRectCoordinates()) {
            CGRect textLineFrameInBoundingRectCoordinates = CGRectOffset(textRectInSnapshotCoordinates, snapshotRectInBoundingRectCoordinates.origin.x, snapshotRectInBoundingRectCoordinates.origin.y);
            textRectInSnapshotCoordinates.scale(textIndicator->contentImageScaleFactor());
            [textPreviews addObject:adoptNS([PAL::alloc_WTTextPreviewInstance() initWithSnapshotImage:adoptCF(CGImageCreateWithImageInRect(snapshotPlatformImage.get(), textRectInSnapshotCoordinates)).get() presentationFrame:textLineFrameInBoundingRectCoordinates]).get()];
        }

        completionHandler(textPreviews.get());
    });
}

void getTextPreviewForRect(WebPageProxy& page, CGRect rect, void (^completionHandler)(_WTTextPreview *))
{
    CGFloat deviceScale = page.deviceScaleFactor();
    WebCore::IntSize bitmapSize(rect.size.width, rect.size.height);
    bitmapSize.scale(deviceScale, deviceScale);

    page.takeSnapshot(WebCore::IntRect(rect), bitmapSize, WebKit::SnapshotOption::Shareable, [rect, completionHandler = makeBlockPtr(completionHandler)](CGImageRef image) {
        if (!image) {
            completionHandler(nil);
            return;
        }

        RetainPtr textPreview = adoptNS([PAL::alloc_WTTextPreviewInstance() initWithSnapshotImage:image presentationFrame:rect]);
        completionHandler(textPreview.get());
    });
}

} // namespace WebKit

#endif // ENABLE(WRITING_TOOLS) && PLATFORM(MAC)
