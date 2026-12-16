// Copyright (C) 2018, 2022 Igalia S.L.
// Copyright (C) 2026 Apple Inc. All rights reserved.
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

#if ENABLE_BUBBLEWRAP_SANDBOX

internal import WebKit_Internal
internal import wtf

@_expose(Cxx)
@used
func xdgDBusProxyBuildSessionArgs(
    _ dbusAddress: consuming WTF.String,
    _ proxyPath: consuming WTF.String,
    _ applicationID: consuming WTF.String,
    _ allowPortals: Bool,
    _ enableLogging: Bool
) -> WebKit.LauncherStringVector {
    var args: [Swift.String] = [
        dbusAddress.description,
        proxyPath.description,
        "--filter",
    ]

    #if ENABLE_MEDIA_SESSION
    args.append("--own=org.mpris.MediaPlayer2.\(applicationID.description).Sandboxed.*")
    #endif

    if allowPortals {
        args.append("--talk=org.freedesktop.portal.Desktop")
    }

    if enableLogging {
        args.append("--log")
    }

    return makeLauncherStringVector(args)
}

#if USE_ATSPI
@_expose(Cxx)
@used
func xdgDBusProxyBuildAccessibilityArgs(
    _ accessibilityBusAddress: consuming WTF.String,
    _ proxyPath: consuming WTF.String,
    _ accessibilityBusName: consuming WTF.String,
    _ enableLogging: Bool
) -> WebKit.LauncherStringVector {
    var args: [Swift.String] = [
        accessibilityBusAddress.description,
        proxyPath.description,
        "--filter",
        "--sloppy-names",
        "--broadcast=org.a11y.atspi.Registry.EventListenerRegistered=@/org/a11y/atspi/registry",
        "--broadcast=org.a11y.atspi.Registry.EventListenerDeregistered=@/org/a11y/atspi/registry",
        "--call=org.a11y.atspi.Registry=org.a11y.atspi.Socket.Embed@/org/a11y/atspi/accessible/root",
        "--call=org.a11y.atspi.Registry=org.a11y.atspi.Socket.Unembed@/org/a11y/atspi/accessible/root",
        "--call=org.a11y.atspi.Registry=org.a11y.atspi.Registry.GetRegisteredEvents@/org/a11y/atspi/registry",
        "--call=org.a11y.atspi.Registry=org.a11y.atspi.DeviceEventController.GetKeystrokeListeners@/org/a11y/atspi/registry/deviceeventcontroller",
        "--call=org.a11y.atspi.Registry=org.a11y.atspi.DeviceEventController.GetDeviceEventListeners@/org/a11y/atspi/registry/deviceeventcontroller",
        "--call=org.a11y.atspi.Registry=org.a11y.atspi.DeviceEventController.NotifyListenersSync@/org/a11y/atspi/registry/deviceeventcontroller",
        "--call=org.a11y.atspi.Registry=org.a11y.atspi.DeviceEventController.NotifyListenersAsync@/org/a11y/atspi/registry/deviceeventcontroller",
        "--own=\(accessibilityBusName.description)",
    ]

    if enableLogging {
        args.append("--log")
    }

    return makeLauncherStringVector(args)
}
#endif

@_expose(Cxx)
@used
func xdgDBusProxyBuildLaunchFdArg(_ syncFd: Int32) -> WTF.String {
    WTF.String(fromUTF8: "--fd=\(syncFd)")
}

@_expose(Cxx)
@used
func xdgDBusProxyBuildProxyExecutableArgs(
    _ executablePath: consuming WTF.String,
    _ proxyFd: Int32
) -> WebKit.LauncherStringVector {
    makeLauncherStringVector([
        executablePath.description,
        "--args=\(proxyFd)",
    ])
}

#endif
