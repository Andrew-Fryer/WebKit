// Copyright (C) 2017 Igalia S.L.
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

#if ENABLE_REMOTE_INSPECTOR

internal import WebKit_Internal

@_expose(Cxx)
@used
func remoteInspectorConfigurePreferences(
    _ preferences: WebKit.WebPreferences,
    _ developerMode: Bool,
    _ canUseHardwareAcceleration: Bool
) {
    if developerMode {
        // Allow developers to inspect the Web Inspector in debug builds without changing settings.
        preferences.setDeveloperExtrasEnabled(true)
        preferences.setLogsPageMessagesToSystemConsoleEnabled(true)
    }
    // The Find banner and Search sidebar use the legacy results=N attribute for recent searches.
    preferences.setSearchInputResultsAttributeEnabled(true)

    // If hardware acceleration is available and not forced already, force it always for the remote inspector view.
    if canUseHardwareAcceleration {
        preferences.setAcceleratedCompositingEnabled(true)
        preferences.setForceCompositingMode(true)
        preferences.setThreadedScrollingEnabled(true)
    }
}

#endif
