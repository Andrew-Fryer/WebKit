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

#if PLATFORM(MAC) && ENABLE(WEBGL)

#import "Helpers/PlatformUtilities.h"
#import "Helpers/Test.h"
#import "WebGLBenchInputs.h"
#import <WebKit/WebFrame.h>
#import <WebKit/WebFrameLoadDelegate.h>
#import <WebKit/WebView.h>
#import <wtf/RetainPtr.h>
#import <wtf/text/MakeString.h>

// WebGLBench in process: the page script of WebGLBenchInputs.h in a WebKitLegacy WebView, whose WebGL contexts run in
// the test process (no GPU process, no IPC). WebGLBenchOverIPC.mm runs the same shapes in a WKWebView.

static bool didFinishLoad;

@interface WebGLBenchLoadDelegate : NSObject <WebFrameLoadDelegate>
@end

@implementation WebGLBenchLoadDelegate
- (void)webView:(WebView *)sender didFinishLoadForFrame:(WebFrame *)frame
{
    didFinishLoad = true;
}
@end

namespace TestWebKitAPI {

using namespace WebGLBenchInputs;

namespace {

class InProcessHost {
public:
    InProcessHost()
        : m_delegate(adoptNS([[WebGLBenchLoadDelegate alloc] init]))
        , m_webView(adoptNS([[WebView alloc] initWithFrame:NSMakeRect(0, 0, 400, 300) frameName:nil groupName:nil]))
    {
        [m_webView setFrameLoadDelegate:m_delegate.get()];
        didFinishLoad = false;
        [[m_webView mainFrame] loadHTMLString:makeString("<!DOCTYPE html><meta charset=utf-8><script>"_s, pageScript, "</script>"_s).createNSString().get() baseURL:nil];
        Util::run(&didFinishLoad);
    }

    ~InProcessHost()
    {
        [m_webView close];
    }

    std::string evaluate(const char* script)
    {
        NSString *result = [m_webView stringByEvaluatingJavaScriptFromString:@(script)];
        return result ? std::string(result.UTF8String) : std::string("error: the script returned no string");
    }

private:
    RetainPtr<WebGLBenchLoadDelegate> m_delegate;
    RetainPtr<WebView> m_webView;
};

} // namespace

TEST(WebGLBench, DrawLoopInProcess)
{
    InProcessHost host;
    runShape(host, drawLoop, Path::InProcess);
}

TEST(WebGLBench, UniformUploadsInProcess)
{
    InProcessHost host;
    runShape(host, uniformUploads, Path::InProcess);
}

TEST(WebGLBench, BufferUploadsInProcess)
{
    InProcessHost host;
    runShape(host, bufferUploads, Path::InProcess);
}

TEST(WebGLBench, TexImageUploadsInProcess)
{
    InProcessHost host;
    runShape(host, texImageUploads, Path::InProcess);
}

TEST(WebGLBench, StateQueriesInProcess)
{
    InProcessHost host;
    runShape(host, stateQueries, Path::InProcess);
}

TEST(WebGLBench, ObjectChurnInProcess)
{
    InProcessHost host;
    runShape(host, objectChurn, Path::InProcess);
}

TEST(WebGLBench, ReadPixelsInProcess)
{
    InProcessHost host;
    runShape(host, readPixels, Path::InProcess);
}

TEST(WebGLBench, ConformanceMixInProcess)
{
    InProcessHost host;
    runShape(host, conformanceMix, Path::InProcess);
}

} // namespace TestWebKitAPI

#endif // PLATFORM(MAC) && ENABLE(WEBGL)
