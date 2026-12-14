// Copyright (C) 2016, 2021, 2026 Apple Inc. All rights reserved.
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

internal import Synchronization
internal import WebKit_Internal
internal import wtf

private struct InspectorUtilitiesState: Sendable {
    var pageLevels: [UInt64: UInt32] = [:]

    func inspectorLevel(for pageID: UInt64?) -> UInt32 {
        if let pageID, let level = pageLevels[pageID] {
            return level + 1
        }
        return 1
    }
}

private let inspectorUtilitiesState = Mutex(InspectorUtilitiesState())

@_expose(Cxx)
@used
func swiftInspectorLevelForPage(_ page: WebKit.WebPageProxy?) -> UInt32 {
    guard let page else {
        return 1
    }

    let pageID = page.identifier().toUInt64()
    return inspectorUtilitiesState.withLock { state in
        state.inspectorLevel(for: pageID)
    }
}

@_expose(Cxx)
@used
func swiftDefaultInspectorPageGroupIdentifierForPage(_ page: WebKit.WebPageProxy?) -> WTF.String {
    let level = swiftInspectorLevelForPage(page)
    switch level {
    case 1:
        return WTF.String("__WebInspectorPageGroupLevel1__")
    case 2:
        return WTF.String("__WebInspectorPageGroupLevel2__")
    default:
        return WTF.String("__WebInspectorPageGroupLevel\(level)__")
    }
}

@_expose(Cxx)
@used
func swiftTrackInspectorPage(_ inspectorPage: WebKit.WebPageProxy, _ inspectedPage: WebKit.WebPageProxy?) {
    let inspectorPageID = inspectorPage.identifier().toUInt64()
    let inspectedPageID = inspectedPage?.identifier().toUInt64()
    inspectorUtilitiesState.withLock { state in
        let level = state.inspectorLevel(for: inspectedPageID)
        state.pageLevels[inspectorPageID] = level
    }
}

@_expose(Cxx)
@used
func swiftUntrackInspectorPage(_ inspectorPage: WebKit.WebPageProxy) {
    let pageID = inspectorPage.identifier().toUInt64()
    inspectorUtilitiesState.withLock { state in
        _ = state.pageLevels.removeValue(forKey: pageID)
    }
}

@_expose(Cxx)
@used
func swiftIsInspectorPage(_ webPage: WebKit.WebPageProxy) -> Bool {
    let pageID = webPage.identifier().toUInt64()
    return inspectorUtilitiesState.withLock { state in
        state.pageLevels[pageID] != nil
    }
}
