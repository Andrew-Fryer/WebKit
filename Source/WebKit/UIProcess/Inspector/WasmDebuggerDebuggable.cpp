/*
 * Copyright (C) 2025 Apple Inc. All rights reserved.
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
#include "WasmDebuggerDebuggable.h"

#if ENABLE(WEBASSEMBLY_DEBUGGER) && ENABLE(REMOTE_INSPECTOR)

#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include "WebProcessProxy.h"
#include <JavaScriptCore/InspectorFrontendChannel.h>
#include <wtf/MainThread.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/URL.h>

namespace WebKit {

using namespace Inspector;

namespace WasmDebuggerDebuggableSupport {

// FIXME: Move to Swift when Vector<Ref<WebPageProxy>> and URL::host() StringView import directly into safe Swift.
StringVector collectPageHosts(WebProcessProxy& process)
{
    StringVector hosts;
    for (Ref page : process.pages()) {
        auto urlString = page->currentURL();
        if (!urlString.isEmpty())
            hosts.append(URL { urlString }.host().toString());
    }
    return hosts;
}

} // namespace WasmDebuggerDebuggableSupport

WTF_MAKE_TZONE_ALLOCATED_IMPL(WasmDebuggerDebuggable);

Ref<WasmDebuggerDebuggable> WasmDebuggerDebuggable::create(WebProcessProxy& process)
{
    return adoptRef(*new WasmDebuggerDebuggable(process));
}

WasmDebuggerDebuggable::WasmDebuggerDebuggable(WebProcessProxy& process)
    : m_process(process)
{
}

void WasmDebuggerDebuggable::detachFromProcess()
{
    m_process = nullptr;
}

WasmDebuggerDebuggable::~WasmDebuggerDebuggable() = default;

// FIXME: Move WasmDebuggerDebuggable overrides to Swift when Swift can implement C++ virtual overrides.
std::optional<ProcessID> WasmDebuggerDebuggable::webContentProcessPID() const
{
    auto pid = WebKit::wasmDebuggerDebuggableWebContentProcessPID(RefPtr { m_process }.get());
    return pid ? std::optional<ProcessID> { pid } : std::nullopt;
}

String WasmDebuggerDebuggable::name() const
{
    return WebKit::wasmDebuggerDebuggableName(RefPtr { m_process }.get());
}

String WasmDebuggerDebuggable::url() const
{
    return WebKit::wasmDebuggerDebuggableURL(RefPtr { m_process }.get());
}

bool WasmDebuggerDebuggable::hasLocalDebugger() const
{
    return WebKit::wasmDebuggerDebuggableHasLocalDebugger();
}

void WasmDebuggerDebuggable::connect(FrontendChannel& channel, bool isAutomaticConnection, bool immediatelyPause)
{
    m_frontendChannel = &channel;

    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, isAutomaticConnection, immediatelyPause] {
        WebKit::wasmDebuggerDebuggableConnect(RefPtr { m_process }.get(), isAutomaticConnection, immediatelyPause);
    });
}

void WasmDebuggerDebuggable::disconnect(FrontendChannel&)
{
    m_frontendChannel = nullptr;

    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }] {
        WebKit::wasmDebuggerDebuggableDisconnect(RefPtr { m_process }.get());
    });
}

void WasmDebuggerDebuggable::dispatchMessageFromRemote(String&& message)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, message = WTF::move(message).isolatedCopy()]() mutable {
        WebKit::wasmDebuggerDebuggableDispatchMessageFromRemote(RefPtr { m_process }.get(), message);
    });
}

void WasmDebuggerDebuggable::setIndicating(bool indicating)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, indicating] {
        WebKit::wasmDebuggerDebuggableSetIndicating(RefPtr { m_process }.get(), indicating);
    });
}

void WasmDebuggerDebuggable::setNameOverride(const String& name)
{
    m_nameOverride = name;
    update();
}

void WasmDebuggerDebuggable::sendResponseToFrontend(const String& response)
{
    if (!m_frontendChannel)
        return;

    // Forward WebAssembly debugging response to the connected RWI frontend
    m_frontendChannel->sendMessageToFrontend(response);
}

} // namespace WebKit

#endif // ENABLE(WEBASSEMBLY_DEBUGGER) && ENABLE(REMOTE_INSPECTOR)
