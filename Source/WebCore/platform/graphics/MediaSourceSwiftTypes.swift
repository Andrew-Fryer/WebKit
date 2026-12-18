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

import WebCore_Private.Core.MediaSourceSwiftTypes
#if WTF_PLATFORM_WATCHOS || WTF_PLATFORM_MACCATALYST
internal import Foundation
internal import wtf
#endif

// The sample buffer players' engine check. AVFoundation and CoreMedia load first, as PAL's checks do, then the player's
// own classes, then the renderer classes.
func sampleBufferRenderingIsAvailable(_ playerClassesAreAvailable: () -> Bool = { true }) -> Bool {
    guard AVFoundationFrameworkIsAvailable, CoreMediaFrameworkIsAvailable, playerClassesAreAvailable(),
        let audioRenderer = AVFoundationClass.AVSampleBufferAudioRenderer,
        AVFoundationClass.AVSampleBufferRenderSynchronizer != nil
    else {
        return false
    }
    return audioRenderer.instancesRespond(to: Selector(("setMuted:")))
}

// MediaTime's ordering. Swift does not import MediaTime's operator<=>, so these compare through isMediaTimeLessThan
// (MediaSourceSwiftTypes.h) and ==. The order is partial: a valid and an invalid time are unordered, so every
// comparison of the two is false, and <= (>=) is less (greater) or equal, not the negation of > (<).
extension WTF.MediaTime {
    func isLess(than other: WTF.MediaTime) -> Bool {
        WebCore.isMediaTimeLessThan(self, other)
    }

    func isLessOrEqual(to other: WTF.MediaTime) -> Bool {
        isLess(than: other) || self == other
    }

    func isGreaterOrEqual(to other: WTF.MediaTime) -> Bool {
        other.isLess(than: self) || self == other
    }

    // std::min and std::max: the first argument unless the second orders before (after) it.
    static func minimum(_ a: WTF.MediaTime, _ b: WTF.MediaTime) -> WTF.MediaTime {
        b.isLess(than: a) ? b : a
    }

    static func maximum(_ a: WTF.MediaTime, _ b: WTF.MediaTime) -> WTF.MediaTime {
        a.isLess(than: b) ? b : a
    }
}

// A logged WTF string as a Swift string. makeSwiftString (WebAuthnConversions.swift) is built only with ENABLE(WEB_AUTHN),
// which watchOS and Mac Catalyst don't have.
func makeLogString(_ string: borrowing WTF.String) -> Swift.String {
    #if !WTF_PLATFORM_WATCHOS && !WTF_PLATFORM_MACCATALYST
    makeSwiftString(string)
    #else
    string.createNSString().get().map { $0 as Swift.String } ?? ""
    #endif
}

// A time in a log message: its JSON.
extension WTF.MediaTime {
    var logJSONString: Swift.String {
        makeLogString(toJSONString())
    }
}

// A size and a sample in a log message: their JSON, as their LogArgument writes it.
extension WebCore.FloatSize {
    var logJSONString: Swift.String {
        makeLogString(toJSONString())
    }
}

extension WebCore.MediaSample {
    var logJSONString: Swift.String {
        makeLogString(toJSONString())
    }
}

// A log line of a class's logger(), logChannel() and logIdentifier(), through willLogFromSwift and logFromSwift.
// SourceBufferPrivate logs through its own willLogFromSwift and logFromSwift members, which read its Logger members;
// the other media source and WebM classes call these.
func mediaSourceLogLine(
    _ logger: borrowing WTF.Logger,
    _ channel: WTFLogChannel,
    _ level: WTFLogLevel,
    _ className: Swift.String,
    _ identifier: UInt64,
    _ method: Swift.String
) {
    guard WebCore.willLogFromSwift(logger, channel, level) else {
        return
    }
    WebCore.logFromSwift(logger, channel, level, className.utf8.span, identifier, method.utf8.span)
}

// The same with a message, which is built only when the line is logged.
func mediaSourceLogLine(
    _ logger: borrowing WTF.Logger,
    _ channel: WTFLogChannel,
    _ level: WTFLogLevel,
    _ className: Swift.String,
    _ identifier: UInt64,
    _ method: Swift.String,
    _ message: () -> Swift.String
) {
    guard WebCore.willLogFromSwift(logger, channel, level) else {
        return
    }
    let message = message()
    WebCore.logFromSwift(logger, channel, level, className.utf8.span, identifier, method.utf8.span, message.utf8.span)
}
