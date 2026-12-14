// Copyright (C) 2010 Apple Inc. All rights reserved.
// Portions Copyright (c) 2010 Motorola Mobility, Inc. All rights reserved.
// Copyright (C) 2012 Igalia S.L.
// Copyright (C) 2013 Gustavo Noronha Silva <gns@gnome.org>.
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

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

// Set default sizes based on InspectorFrontendClientLocal.
private let defaultAttachedSize: UInt32 = 300
private let minimumAttachedWidth: UInt32 = 750
private let minimumAttachedHeight: UInt32 = 250

private let contextMenuItemTagOpenLinkInNewWindow: UInt32 = 1
private let contextMenuItemTagDownloadLinkToDisk: UInt32 = 2
private let contextMenuItemTagOpenImageInNewWindow: UInt32 = 4
private let contextMenuItemTagDownloadImageToDisk: UInt32 = 5
private let contextMenuItemTagOpenFrameInNewWindow: UInt32 = 7
private let contextMenuItemTagOpenMediaInNewWindow: UInt32 = 75

extension WebKit.WebInspectorUIProxy {
    @cxx
    @implementation
    static func inspectorPageURL() -> WTF.String {
        WTF.String(fromUTF8: "resource:///org/webkit/inspector/UserInterface/Main.html")
    }

    @cxx
    @implementation
    static func inspectorTestPageURL() -> WTF.String {
        WTF.String(fromUTF8: "resource:///org/webkit/inspector/UserInterface/Test.html")
    }

    @cxx
    @implementation
    static func infoForLocalDebuggable() -> WebKit.DebuggableInfoData {
        // FIXME <https://webkit.org/b/205536>: this should infer more useful data about the debug target.
        var data = WebKit.DebuggableInfoData.empty()
        data.debuggableType = .WebPage
        return data
    }
}

@_expose(Cxx)
@used
func inspectorExceededDatabaseQuota(_ currentDatabaseUsage: UInt64, _ expectedUsage: UInt64) -> UInt64 {
    let scaledUsage = Double(currentDatabaseUsage) * 1.25
    let proposedUsage: UInt64
    if !scaledUsage.isFinite || scaledUsage >= Double(UInt64.max) {
        proposedUsage = UInt64.max
    } else if scaledUsage <= 0 {
        proposedUsage = 0
    } else {
        proposedUsage = UInt64(scaledUsage)
    }
    return max(expectedUsage, proposedUsage)
}

@_expose(Cxx)
@used
func inspectorShouldAllowNavigation(
    _ hasSourceFrame: Bool,
    _ sourceFrameIsMainFrame: Bool,
    _ isMainOrTestInspectorPage: Bool
) -> Bool {
    // Allow non-main frames to navigate anywhere.
    if hasSourceFrame && !sourceFrameIsMainFrame {
        return true
    }

    // Allow loading of the main inspector file.
    return isMainOrTestInspectorPage
}

@_expose(Cxx)
@used
func inspectorShouldKeepContextMenuItemTag(_ tag: UInt32) -> Bool {
    switch tag {
    case contextMenuItemTagOpenLinkInNewWindow,
        contextMenuItemTagOpenImageInNewWindow,
        contextMenuItemTagOpenFrameInNewWindow,
        contextMenuItemTagOpenMediaInNewWindow,
        contextMenuItemTagDownloadLinkToDisk,
        contextMenuItemTagDownloadImageToDisk:
        return false
    default:
        return true
    }
}

@_expose(Cxx)
@used
func inspectorVersionedDataDirectory(
    _ apiVersion: consuming WTF.String,
    _ directorySeparator: consuming WTF.String
) -> WTF.String {
    let separator = directorySeparator.description
    return WTF.String(fromUTF8: "webkitgtk-\(apiVersion.description)\(separator)WebInspector\(separator)")
}

@_expose(Cxx)
@used
func inspectorConfigureFrontendPreferences(
    _ preferences: WebKit.WebPreferences,
    _ inspectedPagePreferences: WebKit.WebPreferences,
    _ developerMode: Bool
) {
    if developerMode {
        // Allow developers to inspect the Web Inspector in debug builds without changing settings.
        preferences.setDeveloperExtrasEnabled(true)
        preferences.setLogsPageMessagesToSystemConsoleEnabled(true)
    }
    // The Find banner and Search sidebar use the legacy results=N attribute for recent searches.
    preferences.setSearchInputResultsAttributeEnabled(true)
    preferences.setAllowTopNavigationToDataURLs(true)
    preferences.setHiddenPageDOMTimerThrottlingEnabled(false)
    preferences.setAcceleratedCompositingEnabled(inspectedPagePreferences.acceleratedCompositingEnabled())
    preferences.setForceCompositingMode(inspectedPagePreferences.forceCompositingMode())
    preferences.setThreadedScrollingEnabled(inspectedPagePreferences.threadedScrollingEnabled())
}

@_expose(Cxx)
@used
func inspectorCanAttach(_ inspectedPageWidth: UInt32, _ inspectedPageHeight: UInt32) -> Bool {
    let maximumAttachedHeight = UInt32(UInt64(inspectedPageHeight) * 3 / 4)
    return minimumAttachedHeight <= maximumAttachedHeight && minimumAttachedWidth <= inspectedPageWidth
}

@_expose(Cxx)
@used
func inspectorInitialAttachedSize(_ isBottom: Bool, _ inspectedDimension: UInt32) -> UInt32 {
    let minimumSize = isBottom ? minimumAttachedHeight : minimumAttachedWidth
    let maximumAttachedSize = UInt32(UInt64(inspectedDimension) * 3 / 4)
    return max(minimumSize, min(defaultAttachedSize, maximumAttachedSize))
}
