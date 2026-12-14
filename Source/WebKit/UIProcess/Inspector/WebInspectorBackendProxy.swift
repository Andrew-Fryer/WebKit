// Copyright (C) 2010-2026 Apple Inc. All rights reserved.
// Portions Copyright (c) 2011 Motorola Mobility, Inc. All rights reserved.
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

extension WebKit.WebInspectorBackendProxy {
    @cxx
    @implementation
    func requestOpenLocalInspectorFrontend() {
        proxy()?.requestOpenLocalInspectorFrontend()
    }

    @cxx
    @implementation
    func didClose() {
        proxy()?.didClose()
    }

    @cxx
    @implementation
    func bringToFront() {
        proxy()?.bringToFront()
    }

    @cxx
    @implementation
    func elementSelectionChanged(_ active: Bool) {
        proxy()?.elementSelectionChanged(active)
    }

    @cxx
    @implementation
    func timelineRecordingChanged(_ active: Bool) {
        proxy()?.timelineRecordingChanged(active)
    }

    @cxx
    @implementation
    func showPaintRectsChanged(_ show: Bool) {
        proxy()?.showPaintRectsChanged(show)
    }

    @cxx
    @implementation
    func setDeveloperPreferenceOverride(
        _ developerPreference: WebKit.WebInspectorBackendProxy.InspectorDeveloperPreference,
        _ overrideValue: WebKit.WebInspectorBackendProxy.OptionalBool
    ) {
        proxy()?.setDeveloperPreferenceOverride(developerPreference, overrideValue)
    }

    #if ENABLE_INSPECTOR_NETWORK_THROTTLING
    @cxx
    @implementation
    func setEmulatedConditions(
        _ bandwidthBytesPerSecond: WebKit.WebInspectorBackendProxy.OptionalUInt64,
        _ latency: WTF.Seconds
    ) {
        proxy()?.setEmulatedConditions(bandwidthBytesPerSecond, latency)
    }
    #endif

    @cxx
    @implementation
    func attachAvailabilityChanged(_ available: Bool) {
        proxy()?.attachAvailabilityChanged(available)
    }
}
