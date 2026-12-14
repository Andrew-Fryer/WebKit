/*
 * Copyright (C) 2018 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "WebPageDebuggable.h"

#if ENABLE(REMOTE_INSPECTOR)

#include "WebKit-Swift.h"
#include "WebPageInspectorController.h"
#include "WebPageProxy.h"
#include <wtf/MainThread.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

using namespace Inspector;

namespace WebPageDebuggableSupport {

String mainFrameTitle(WebPageProxy& page)
{
    if (RefPtr mainFrame = page.mainFrame())
        return mainFrame->title();
    return { };
}

String mainFrameURL(WebPageProxy& page)
{
    if (RefPtr mainFrame = page.mainFrame())
        return mainFrame->url().string();
    return { };
}

// FIXME: Move to Swift when WebPageProxy::inspectorController() is directly accessible from Swift.
bool hasLocalFrontend(WebPageProxy& page)
{
    return page.inspectorController().hasLocalFrontend();
}

void dispatchMessageFromFrontend(WebPageProxy& page, const String& message)
{
    page.inspectorController().dispatchMessageFromFrontend(String { message });
}

void setIndicating(WebPageProxy& page, bool indicating)
{
    page.inspectorController().setIndicating(indicating);
}

} // namespace WebPageDebuggableSupport

WTF_MAKE_TZONE_ALLOCATED_IMPL(WebPageDebuggable);

Ref<WebPageDebuggable> WebPageDebuggable::create(WebPageProxy& page)
{
    return adoptRef(*new WebPageDebuggable(page));
}

WebPageDebuggable::WebPageDebuggable(WebPageProxy& page)
    : m_page(page)
{
}

void WebPageDebuggable::detachFromPage()
{
    m_page = nullptr;
}

WebPageDebuggable::~WebPageDebuggable() = default;

// FIXME: Move WebPageDebuggable overrides to Swift when Swift can implement C++ virtual overrides.
String WebPageDebuggable::name() const
{
    String name;
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &name] {
        name = WebKit::webPageDebuggableName(RefPtr { m_page }.get()).isolatedCopy();
    });
    return name;
}

String WebPageDebuggable::url() const
{
    String url;
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &url] {
        url = WebKit::webPageDebuggableURL(RefPtr { m_page }.get()).isolatedCopy();
    });
    return url;
}

bool WebPageDebuggable::hasLocalDebugger() const
{
    bool hasLocalDebugger = false;
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &hasLocalDebugger] {
        hasLocalDebugger = WebKit::webPageDebuggableHasLocalDebugger(RefPtr { m_page }.get());
    });
    return hasLocalDebugger;
}

void WebPageDebuggable::connect(FrontendChannel& channel, bool isAutomaticConnection, bool immediatelyPause)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &channel, isAutomaticConnection, immediatelyPause] {
        if (RefPtr page = m_page)
            page->inspectorController().connectFrontend(channel, isAutomaticConnection, immediatelyPause);
    });
}

void WebPageDebuggable::disconnect(FrontendChannel& channel)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &channel] {
        if (RefPtr page = m_page)
            page->inspectorController().disconnectFrontend(channel);
    });
}

void WebPageDebuggable::dispatchMessageFromRemote(String&& message)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, message = WTF::move(message).isolatedCopy()]() mutable {
        WebKit::webPageDebuggableDispatchMessageFromRemote(RefPtr { m_page }.get(), message);
    });
}

void WebPageDebuggable::setIndicating(bool indicating)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, indicating] {
        WebKit::webPageDebuggableSetIndicating(RefPtr { m_page }.get(), indicating);
    });
}

void WebPageDebuggable::setNameOverride(const String& name)
{
    m_nameOverride = name;
    update();
}

} // namespace WebKit

#endif // ENABLE(REMOTE_INSPECTOR)
