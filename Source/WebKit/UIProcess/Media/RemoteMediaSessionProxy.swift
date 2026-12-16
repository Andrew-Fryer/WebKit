// Copyright (C) 2025-2026 Apple Inc. All rights reserved.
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

#if ENABLE_VIDEO || ENABLE_WEB_AUDIO

internal import WebCore_Private
internal import WebKit_Internal

extension WebKit.RemoteMediaSessionProxy {
    @cxx
    @implementation
    override func commitPlaybackAdmission(_ state: WebCore.PlatformMediaSessionState) -> Bool {
        // The content process already decided whether playback may begin — this proxy only mirrors
        // that decision, so there is no pause-race to check locally; committing always succeeds.
        setState(.Playing)
        return true
    }

    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    @cxx
    @implementation
    override func setShouldPlayToPlaybackTarget(_ shouldPlay: Bool) {
        sendClientMessage(.SetShouldPlayToPlaybackTarget, sessionIdentifier(), shouldPlay)
    }
    #endif

    @cxx
    @implementation
    func messageSenderDestinationID() -> UInt64 {
        numericCast(pageIdentifier().toUInt64())
    }
}

#endif
