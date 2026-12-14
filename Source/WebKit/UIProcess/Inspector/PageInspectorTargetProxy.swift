// Copyright (C) 2025, 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private func resolvePageTarget(
    _ page: WebKit.WebPageProxy,
    _ provisionalPage: WebKit.ProvisionalPageProxy?
) -> (process: WebKit.WebProcessProxy, pageID: WebCore.PageIdentifier)? {
    if let provisionalPage,
        let process = WebKit.PageInspectorTargetProxySupport.provisionalPageProcess(provisionalPage)
    {
        return (process, provisionalPage.webPageID())
    }

    guard page.hasRunningProcess() else {
        return nil
    }

    return (page.legacyMainFrameProcess(), page.webPageIDInMainFrameProcess())
}

@_expose(Cxx)
@used
func pageInspectorTargetConnect(
    _ page: WebKit.WebPageProxy,
    _ provisionalPage: WebKit.ProvisionalPageProxy?,
    _ connectionType: WebKit.FrontendChannelConnectionType
) {
    guard let target = resolvePageTarget(page, provisionalPage) else {
        return
    }

    WebKit.PageInspectorTargetProxySupport.sendConnectInspector(target.process, target.pageID, connectionType)
}

@_expose(Cxx)
@used
func pageInspectorTargetDisconnect(
    _ page: WebKit.WebPageProxy,
    _ provisionalPage: WebKit.ProvisionalPageProxy?
) {
    guard let target = resolvePageTarget(page, provisionalPage) else {
        return
    }

    WebKit.PageInspectorTargetProxySupport.sendDisconnectInspector(target.process, target.pageID)
}

@_expose(Cxx)
@used
func pageInspectorTargetSendMessage(
    _ page: WebKit.WebPageProxy,
    _ provisionalPage: WebKit.ProvisionalPageProxy?,
    _ message: consuming WTF.String
) {
    guard let target = resolvePageTarget(page, provisionalPage) else {
        return
    }

    WebKit.PageInspectorTargetProxySupport.sendMessageToTargetBackend(target.process, target.pageID, message)
}

@_expose(Cxx)
@used
func pageInspectorTargetIsProvisional(_ provisionalPage: WebKit.ProvisionalPageProxy?) -> Bool {
    provisionalPage != nil
}

// Not stored like a frame target's: the page can change process without a new target, as on its first launch.
// Read it the way connect() picks the process.
@_expose(Cxx)
@used
func pageInspectorTargetProcessIdentifier(
    _ page: WebKit.WebPageProxy,
    _ provisionalPage: WebKit.ProvisionalPageProxy?
) -> WTF.String {
    guard let target = resolvePageTarget(page, provisionalPage) else {
        return WTF.String()
    }

    return inspectorTargetProcessIdentifierString(target.process.coreProcessIdentifier())
}
