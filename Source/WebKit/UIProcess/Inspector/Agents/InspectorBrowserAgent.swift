// Copyright (C) 2020, 2026 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebKit_Internal
internal import wtf

@_expose(Cxx)
@used
func inspectorBrowserAgentEnable(_ isCurrentlyEnabled: Bool) -> WTF.String {
    isCurrentlyEnabled ? WTF.String("Browser domain already enabled") : WTF.String()
}

@_expose(Cxx)
@used
func inspectorBrowserAgentDisable(_ isCurrentlyEnabled: Bool) -> WTF.String {
    isCurrentlyEnabled ? WTF.String() : WTF.String("Browser domain already disabled")
}

@_expose(Cxx)
@used
func inspectorBrowserAgentBuildExtensionsEnabledPayload(
    _ entries: consuming WebKit.InspectorBrowserAgentSupport.ExtensionEntries
) -> WebKit.InspectorBrowserAgentSupport.RefPtrJSONArray {
    let payloadRef = WTF.JSONImpl.Array.create()
    let payload = payloadRef.get()
    let extensionIdKey = WTF.String("extensionId")
    let nameKey = WTF.String("name")

    for index in 0..<entries.size() {
        let entry = entries[index]
        let extensionObjectRef = WTF.JSONImpl.Object.create()
        let extensionObject = extensionObjectRef.get()
        extensionObject.setString(extensionIdKey, entry.id)
        extensionObject.setString(nameKey, entry.name)
        WebKit.InspectorBrowserAgentSupport.appendJSONObject(payload, extensionObject)
    }

    return WebKit.InspectorBrowserAgentSupport.makeRefPtrJSONArray(payload)
}

@_expose(Cxx)
@used
func inspectorBrowserAgentBuildExtensionsDisabledPayload(
    _ extensionIDs: consuming WebKit.InspectorBrowserAgentSupport.ExtensionIDs
) -> WebKit.InspectorBrowserAgentSupport.RefPtrJSONArray {
    let payloadRef = WTF.JSONImpl.Array.create()
    let payload = payloadRef.get()

    for index in 0..<extensionIDs.size() {
        payload.pushString(extensionIDs[index])
    }

    return WebKit.InspectorBrowserAgentSupport.makeRefPtrJSONArray(payload)
}
