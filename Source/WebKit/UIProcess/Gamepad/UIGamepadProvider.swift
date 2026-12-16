// Copyright (C) 2016, 2026 Apple Inc. All rights reserved.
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

#if ENABLE_GAMEPAD

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

extension WebKit.UIGamepadProvider {
    @cxx
    @implementation
    func gamepadSyncTimerFired() {
        guard let webPageProxy = platformWebPageProxyForGamepadInput(),
            containsProcessPoolForPage(webPageProxy)
        else {
            return
        }

        let visibility: WebCore.EventMakesGamepadsVisible = m_shouldMakeGamepadsVisibleOnSync ? .Yes : .No
        webPageProxy.gamepadActivity(snapshotGamepads(), visibility)

        #if WTF_PLATFORM_VISION
        webPageProxy.setGamepadsConnected(isAnyGamepadConnected())
        #endif

        m_shouldMakeGamepadsVisibleOnSync = false
    }

    @cxx
    @implementation
    func processPoolStartedUsingGamepads(_ pool: WebKit.WebProcessPool) {
        precondition(WTF.isMainRunLoop())
        setProcessPoolUsingGamepads(pool, true)

        if !m_isMonitoringGamepads && platformWebPageProxyForGamepadInput() != nil {
            startMonitoringGamepads()
        }
    }

    @cxx
    @implementation
    func processPoolStoppedUsingGamepads(_ pool: WebKit.WebProcessPool) {
        precondition(WTF.isMainRunLoop())
        setProcessPoolUsingGamepads(pool, false)

        if m_isMonitoringGamepads && platformWebPageProxyForGamepadInput() == nil {
            platformStopMonitoringInput()
        }
    }

    @cxx
    @implementation
    func viewBecameActive(_ page: WebKit.WebPageProxy) {
        if !containsProcessPoolForPage(page) {
            return
        }

        if !m_isMonitoringGamepads {
            startMonitoringGamepads()
        }

        #if WTF_PLATFORM_VISION
        page.setGamepadsConnected(isAnyGamepadConnected())
        #endif

        if platformWebPageProxyForGamepadInput() != nil {
            platformStartMonitoringInput()
        }
    }

    @cxx
    @implementation
    func viewBecameInactive(_ page: WebKit.WebPageProxy) {
        #if WTF_PLATFORM_VISION
        page.setGamepadsConnected(false)
        #endif

        let pageForGamepadInput = platformWebPageProxyForGamepadInput()
        if pageForGamepadInput == nil
            || pageForGamepadInput?.identifier().toUInt64() == page.identifier().toUInt64()
        {
            platformStopMonitoringInput()
        }
    }

    @cxx
    @implementation
    func startMonitoringGamepads() {
        precondition(WTF.isMainRunLoop())

        if m_isMonitoringGamepads {
            return
        }

        WebKit.LogChannel.Gamepad().releaseLog
            .log(
                "UIGamepadProvider::startMonitoringGamepads - Starting gamepad monitoring"
            )

        m_isMonitoringGamepads = true
        setPlatformMonitoringGamepads(true)
    }

    @cxx
    @implementation
    func stopMonitoringGamepads() {
        precondition(WTF.isMainRunLoop())

        if !m_isMonitoringGamepads {
            return
        }

        let currentCount = numberOfConnectedGamepads()
        WebKit.LogChannel.Gamepad().releaseLog
            .log(
                "UIGamepadProvider::stopMonitoringGamepads - Clearing m_gamepads vector of size \(currentCount)"
            )

        m_isMonitoringGamepads = false
        setPlatformMonitoringGamepads(false)
    }
}

#endif
