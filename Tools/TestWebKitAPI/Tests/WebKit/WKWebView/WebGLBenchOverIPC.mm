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
#import "Helpers/cocoa/TestWKWebView.h"
#import "WebGLBenchInputs.h"
#import <WebKit/WKWebViewConfigurationPrivate.h>
#import <WebKit/WKWebsiteDataStorePrivate.h>
#import <wtf/RetainPtr.h>
#import <wtf/text/MakeString.h>

// WebGLBench over IPC: the page script of WebGLBenchInputs.h in a WKWebView, whose web process sends every WebGL call to
// the GPU process. The shapes of WebGLBenchInProcess.mm are these, run in a WebKitLegacy view, where the contexts run in
// the test process.

namespace TestWebKitAPI {

using namespace WebGLBenchInputs;

namespace {

class OverIPCHost {
public:
    OverIPCHost()
    {
        RetainPtr configuration = adoptNS([[WKWebViewConfiguration alloc] init]);
        [configuration setWebsiteDataStore:[WKWebsiteDataStore nonPersistentDataStore]];
        m_webView = adoptNS([[TestWKWebView alloc] initWithFrame:NSMakeRect(0, 0, 400, 300) configuration:configuration.get()]);
        [m_webView synchronouslyLoadHTMLString:makeString("<!DOCTYPE html><meta charset=utf-8><script>"_s, pageScript, "</script>"_s).createNSString().get()];
    }

    std::string evaluate(const char* script)
    {
        id result = [m_webView objectByEvaluatingJavaScript:@(script)];
        return [result isKindOfClass:NSString.class] ? std::string([(NSString *)result UTF8String]) : std::string("error: the script returned no string");
    }

private:
    RetainPtr<TestWKWebView> m_webView;
};

} // namespace

// Starts the process and runs no shape, for the cost of start-up alone.
TEST(WebGLBench, StartUp)
{
}

TEST(WebGLBench, DrawLoopOverIPC)
{
    OverIPCHost host;
    runShape(host, drawLoop, Path::OverIPC);
}

TEST(WebGLBench, UniformUploadsOverIPC)
{
    OverIPCHost host;
    runShape(host, uniformUploads, Path::OverIPC);
}

TEST(WebGLBench, BufferUploadsOverIPC)
{
    OverIPCHost host;
    runShape(host, bufferUploads, Path::OverIPC);
}

TEST(WebGLBench, TexImageUploadsOverIPC)
{
    OverIPCHost host;
    runShape(host, texImageUploads, Path::OverIPC);
}

TEST(WebGLBench, StateQueriesOverIPC)
{
    OverIPCHost host;
    runShape(host, stateQueries, Path::OverIPC);
}

TEST(WebGLBench, ObjectChurnOverIPC)
{
    OverIPCHost host;
    runShape(host, objectChurn, Path::OverIPC);
}

TEST(WebGLBench, ReadPixelsOverIPC)
{
    OverIPCHost host;
    runShape(host, readPixels, Path::OverIPC);
}

TEST(WebGLBench, ConformanceMixOverIPC)
{
    OverIPCHost host;
    runShape(host, conformanceMix, Path::OverIPC);
}

} // namespace TestWebKitAPI

#endif // PLATFORM(MAC) && ENABLE(WEBGL)
