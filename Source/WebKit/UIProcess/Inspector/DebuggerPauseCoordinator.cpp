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

#include "config.h"
#include "DebuggerPauseCoordinator.h"

#include "BrowsingContextGroup.h"
#include "MessageSenderInlines.h"
#include "ProvisionalPageProxy.h"
#include "WebInspectorBackendMessages.h"
#include "WebKit-Swift.h"
#include "WebPageInspectorController.h"
#include "WebPageProxy.h"
#include "WebProcessProxy.h"
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

namespace DebuggerPauseCoordinatorSupport {

// FIXME: Remove when Swift finds WeakPtr<WebProcessProxy> constructors directly.
WeakPtrWebProcessProxy makeWeakPtr(WebProcessProxy& process)
{
    return process;
}

// FIXME: Move to Swift when WebPageProxy::inspectorController() is directly accessible from Swift.
bool isMainFrameNavigating(WebPageProxy& page)
{
    return page.inspectorController().isMainFrameNavigating();
}

void notifySessionDidChange(WebPageProxy& page, WebCore::DebuggerPauseSessionIdentifier sessionID, bool isPaused, const StringVector& stoppingTargetIDs)
{
    page.inspectorController().debuggerPauseSessionDidChange(sessionID, isPaused, stoppingTargetIDs);
}

// FIXME: Move to Swift when WebInspectorBackend.messages.in generates Swift senders.
void sendDebuggerSuspension(WebProcessProxy& process, WebCore::PageIdentifier pageID, WebCore::DebuggerPauseSessionIdentifier sessionID, bool suspend)
{
    if (suspend)
        process.send(Messages::WebInspectorBackend::SuspendForDebugger(sessionID), pageID);
    else
        process.send(Messages::WebInspectorBackend::ResumeFromDebugger(sessionID), pageID);
}

// FIXME: Move to Swift when WTF::Function closures bridge on non-Cocoa platforms.
PauseTargetPages collectBrowsingContextGroupPages(WebPageProxy& inspectedPage)
{
    PauseTargetPages targets;
    Ref group = inspectedPage.browsingContextGroup();
    group->forEachPage([&](WebPageProxy& page) {
        page.forEachWebContentProcess([&](WebProcessProxy& process, WebCore::PageIdentifier pageID) {
            targets.append({ &process, pageID });
        });

        // forEachWebContentProcess() skips the provisional page, which can commit during the session, unless its navigation leaves the group.
        if (RefPtr provisionalPage = page.provisionalPageProxy(); provisionalPage && &provisionalPage->browsingContextGroup() == group.ptr())
            targets.append({ &provisionalPage->process(), provisionalPage->webPageID() });
    });
    return targets;
}

} // namespace DebuggerPauseCoordinatorSupport

WTF_MAKE_TZONE_ALLOCATED_IMPL(DebuggerPauseCoordinator);

// FIXME: Move DebuggerPauseCoordinator methods to Swift when @cxx @implementation supports C++ value types.
DebuggerPauseCoordinator::DebuggerPauseCoordinator(WebPageProxy& page)
    : m_swiftState(WTF::makeUniqueWithoutFastMallocCheck<DebuggerPauseCoordinatorSwiftState>(DebuggerPauseCoordinatorSwiftState::init(&page)))
{
}

DebuggerPauseCoordinator::~DebuggerPauseCoordinator()
{
    m_swiftState->destroy();
}

void DebuggerPauseCoordinator::frameDidPause(WebProcessProxy& process, WebCore::FrameIdentifier frameID)
{
    m_swiftState->frameDidPause(&process, frameID);
}

void DebuggerPauseCoordinator::frameDidContinue(WebProcessProxy& process, WebCore::FrameIdentifier frameID)
{
    m_swiftState->frameDidContinue(&process, frameID);
}

void DebuggerPauseCoordinator::frameDidChangeProcess(WebCore::FrameIdentifier frameID, WebCore::ProcessIdentifier newProcessID)
{
    m_swiftState->frameDidChangeProcess(frameID, newProcessID);
}

void DebuggerPauseCoordinator::frameWillBeDestroyed(WebCore::FrameIdentifier frameID)
{
    m_swiftState->frameWillBeDestroyed(frameID);
}

void DebuggerPauseCoordinator::processDidTerminate(WebProcessProxy& process)
{
    m_swiftState->processDidTerminate(&process);
}

void DebuggerPauseCoordinator::pageWasAdded(WebProcessProxy& process, WebCore::PageIdentifier pageID)
{
    m_swiftState->pageWasAdded(&process, pageID);
}

void DebuggerPauseCoordinator::mainFrameDidStartProvisionalLoad()
{
    m_swiftState->mainFrameDidStartProvisionalLoad();
}

void DebuggerPauseCoordinator::openSessionIfFramesAreStopping()
{
    m_swiftState->openSessionIfFramesAreStopping();
}

void DebuggerPauseCoordinator::closeSession()
{
    m_swiftState->closeSession();
}

} // namespace WebKit
