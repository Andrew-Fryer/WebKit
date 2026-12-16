/*
 * Copyright (C) 2015-2022 Apple Inc. All rights reserved.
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
#import "WKTextFinderClient.h"

#if PLATFORM(MAC)

#import "APIFindClient.h"
#import "APIFindMatchesClient.h"
#import "WebFindOptions.h"
#import "WebImage.h"
#import "WebPageProxy.h"
#import <WebCore/NativeImage.h>
#import <pal/spi/mac/NSTextFinderSPI.h>
#import <wtf/BlockPtr.h>
#import <wtf/TZoneMallocInlines.h>
#import <wtf/WeakObjCPtr.h>
#import <wtf/cocoa/VectorCocoa.h>

@interface WKTextFinderMatch () <NSTextFinderAsynchronousDocumentFindMatch>
@end

@implementation WKTextFinderMatch {
    WeakObjCPtr<WKTextFinderClient> _client;
    WeakObjCPtr<NSView> _view;
    RetainPtr<NSArray> _rects;
    unsigned _index;
    BOOL _representsSelection;
}

- (instancetype)initWithClient:(WKTextFinderClient *)client view:(NSView *)view index:(unsigned)index rects:(NSArray *)rects representsSelection:(BOOL)representsSelection
{
    self = [super init];

    if (!self)
        return nil;

    _client = client;
    _view = view;
    _rects = rects;
    _index = index;
    _representsSelection = representsSelection;

    return self;
}

- (NSView *)containingView
{
    // To maintain binary compatibility, this is weakly held even though `containingView` is marked `retain`.
    return _view.getAutoreleased();
}

- (NSArray *)textRects
{
    return _rects.get();
}

- (void)generateTextImage:(void (^)(NSImage *generatedImage))completionHandler
{
    RetainPtr strongClient = _client.get();
    if (!strongClient)
        return completionHandler(nil);

    [strongClient getImageForMatchResult:self completionHandler:completionHandler];
}

- (unsigned)index
{
    return _index;
}

- (BOOL)representsSelection
{
    return _representsSelection;
}

@end

namespace WebKit {
using namespace WebCore;

class TextFinderFindClient : public API::FindMatchesClient, public API::FindClient {
    WTF_MAKE_TZONE_ALLOCATED_INLINE(TextFinderFindClient);
public:
    explicit TextFinderFindClient(WKTextFinderClient *textFinderClient)
        : m_textFinderClient(textFinderClient)
    {
    }

private:
    void didFindStringMatches(WebPageProxy* page, const String&, const Vector<Vector<WebCore::IntRect>>& matchRects, int32_t) override
    {
        [m_textFinderClient didFindStringMatchesWithRects:createNSArray(matchRects, [](auto& rects) { return createNSArray(rects); }).get() didWrapAround:NO];
    }

    void didGetImageForMatchResult(WebPageProxy* page, WebImage* image, int32_t index) override
    {
        if (![m_textFinderClient hasPendingImageReply])
            return;

        auto size = image->size();
        size.scale(1 / page->deviceScaleFactor());

        auto nativeImage = image->copyNativeImage(WebCore::DontCopyBackingStore);
        if (!nativeImage)
            return;

        [m_textFinderClient didGetImageForMatchResult:adoptNS([[NSImage alloc] initWithCGImage:nativeImage->platformImage().get() size:size]).get()];
    }

    void didFindString(WebPageProxy*, const String&, const Vector<WebCore::IntRect>& matchRects, uint32_t, int32_t, bool didWrapAround) override
    {
        // NSTextFinder asked for one match and only looks at the first one, so return just the match
        // that was found, however many there are.
        [m_textFinderClient didFindSelectedMatchWithRects:createNSArray(matchRects).get() didWrapAround:didWrapAround];
    }

    void didFailToFindString(WebPageProxy*, const String& string) override
    {
        [m_textFinderClient didFindStringMatchesWithRects:@[ ] didWrapAround:NO];
    }

    const RetainPtr<WKTextFinderClient> m_textFinderClient;
};

void setTextFinderFindClients(WebPageProxy& page, WKTextFinderClient *textFinderClient)
{
    if (!textFinderClient) {
        page.setFindMatchesClient(nullptr);
        page.setFindClient(nullptr);
        return;
    }

    page.setFindMatchesClient(makeUnique<TextFinderFindClient>(textFinderClient));
    page.setFindClient(makeUnique<TextFinderFindClient>(textFinderClient));
}

void findStringForTextFinder(WebPageProxy& page, NSString *targetString, uint16_t findOptions, unsigned maxMatchCount)
{
    page.findString(targetString, OptionSet<FindOptions>::fromRaw(findOptions), maxMatchCount);
}

void findStringMatchesForTextFinder(WebPageProxy& page, NSString *targetString, uint16_t findOptions, unsigned maxMatchCount)
{
    page.findStringMatches(targetString, OptionSet<FindOptions>::fromRaw(findOptions), maxMatchCount);
}

void getSelectedTextForTextFinder(WebPageProxy& page, void (^completionHandler)(NSString *))
{
    page.getSelectionOrContentsAsString([completionHandler = makeBlockPtr(completionHandler)](const String& string) {
        completionHandler(string.createNSString().get());
    });
}

} // namespace WebKit

#endif // PLATFORM(MAC)
