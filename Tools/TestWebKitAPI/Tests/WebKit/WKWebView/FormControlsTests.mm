/*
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

#import "config.h"

#if PLATFORM(MAC)

#import "Helpers/PlatformUtilities.h"
#import "Helpers/Test.h"
#import "Helpers/Utilities.h"
#import "Helpers/cocoa/SiteIsolationTestUtilities.h"
#import "Helpers/cocoa/TestWKWebView.h"
#import <WebKit/WKProcessPoolPrivate.h>
#import <WebKit/WKWebViewConfigurationPrivate.h>
#import <WebKit/WKWebViewPrivate.h>
#import <wtf/RetainPtr.h>

namespace TestWebKitAPI {

// With the form control refresh off, a scroller with classic scroll bars both ways paints its scroll corner with
// AppKit, which the GPU process draws on a rendering backend's queue, off its main thread.
TEST(FormControlsTests, ScrollCornerDrawingKeepsGPUProcess)
{
    RetainPtr configuration = adoptNS([[WKWebViewConfiguration alloc] init]);
    setFeatureEnabled(configuration.get(), @"FormControlRefreshEnabled", false);
    RetainPtr webView = adoptNS([[TestWKWebView alloc] initWithFrame:NSMakeRect(0, 0, 400, 300) configuration:configuration.get()]);
    [webView synchronouslyLoadHTMLString:@"<p>Scroll corners</p>"];
    [webView waitForNextPresentationUpdate];

    RetainPtr processPool = [configuration processPool];
    Util::waitFor([&] {
        return !![processPool _gpuProcessIdentifier];
    });
    auto gpuProcessIdentifier = [processPool _gpuProcessIdentifier];
    ASSERT_NE(gpuProcessIdentifier, 0);
    auto webProcessIdentifier = [webView _webProcessIdentifier];

    [webView objectByEvaluatingJavaScript:@"document.body.innerHTML = \"<div style='width: 200px; height: 100px; overflow: scroll'><div style='width: 1000px; height: 1000px'></div></div><textarea wrap=off style='width: 200px; height: 100px'>\" + 'x'.repeat(500) + '\\n'.repeat(50) + '</textarea>'"];
    for (unsigned i = 0; i < 5; ++i)
        [webView waitForNextPresentationUpdate];

    // A crash of the GPU process relaunches it with another identifier; give it half a second to show.
    Util::waitFor([&] {
        return [processPool _gpuProcessIdentifier] != gpuProcessIdentifier;
    }, 5);
    EXPECT_EQ([processPool _gpuProcessIdentifier], gpuProcessIdentifier);
    EXPECT_EQ([webView _webProcessIdentifier], webProcessIdentifier);
}

} // namespace TestWebKitAPI

#endif // PLATFORM(MAC)
