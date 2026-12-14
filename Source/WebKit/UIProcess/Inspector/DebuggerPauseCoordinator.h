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

#pragma once

#include "WebProcessProxy.h"
#include <WebCore/DebuggerPauseSessionIdentifier.h>
#include <WebCore/FrameIdentifier.h>
#include <WebCore/PageIdentifier.h>
#include <WebCore/ProcessIdentifier.h>
#include <memory>
#include <wtf/CheckedPtr.h>
#include <wtf/Noncopyable.h>
#include <wtf/RefPtr.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/WeakPtr.h>
#include <wtf/text/WTFString.h>

namespace WebKit {

class DebuggerPauseCoordinatorSwiftState;
class WebPageProxy;
class WebProcessProxy;

namespace DebuggerPauseCoordinatorSupport {

using WeakPtrWebProcessProxy = WeakPtr<WebProcessProxy>;
using StringVector = Vector<String>;

struct PauseTargetPage {
    RefPtr<WebProcessProxy> process;
    WebCore::PageIdentifier pageID;
};

using PauseTargetPages = Vector<PauseTargetPage>;

WeakPtrWebProcessProxy makeWeakPtr(WebProcessProxy&);
bool isMainFrameNavigating(WebPageProxy&);
void notifySessionDidChange(WebPageProxy&, WebCore::DebuggerPauseSessionIdentifier, bool isPaused, const StringVector& stoppingTargetIDs);
void sendDebuggerSuspension(WebProcessProxy&, WebCore::PageIdentifier, WebCore::DebuggerPauseSessionIdentifier, bool suspend);
PauseTargetPages collectBrowsingContextGroupPages(WebPageProxy&);

} // namespace DebuggerPauseCoordinatorSupport

class DebuggerPauseCoordinator final : public CanMakeCheckedPtr<DebuggerPauseCoordinator> {
    WTF_MAKE_TZONE_ALLOCATED(DebuggerPauseCoordinator);
    WTF_MAKE_NONCOPYABLE(DebuggerPauseCoordinator);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(DebuggerPauseCoordinator);
public:
    explicit DebuggerPauseCoordinator(WebPageProxy&);
    ~DebuggerPauseCoordinator();

    void frameDidPause(WebProcessProxy&, WebCore::FrameIdentifier);
    void frameDidContinue(WebProcessProxy&, WebCore::FrameIdentifier);

    void pageWasAdded(WebProcessProxy&, WebCore::PageIdentifier);
    void frameDidChangeProcess(WebCore::FrameIdentifier, WebCore::ProcessIdentifier newProcessID);
    void frameWillBeDestroyed(WebCore::FrameIdentifier);
    void processDidTerminate(WebProcessProxy&);
    void mainFrameDidStartProvisionalLoad();
    void openSessionIfFramesAreStopping();
    void closeSession();

private:
    const std::unique_ptr<DebuggerPauseCoordinatorSwiftState> m_swiftState;
};

static_assert(!std::is_trivially_destructible_v<DebuggerPauseCoordinator>);

} // namespace WebKit
