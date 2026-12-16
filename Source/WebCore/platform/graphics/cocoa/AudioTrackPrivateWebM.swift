// Copyright (C) 2020 Apple Inc. All rights reserved.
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

#if ENABLE_MEDIA_SOURCE

import WebCore_Private.Core.AudioTrackPrivateWebM
import WebCore_Private.Core.MediaSourceSwiftTypes
import WebCore_Private.Core.SourceBufferParserWebM

extension WebCore.AudioTrackPrivateWebM {
    @cxx
    @implementation
    override func id() -> WebCore.TrackID {
        m_track.webMTrackID
    }

    @cxx
    @implementation
    override func label() -> WTF.String {
        if m_label.isNull() {
            m_label = m_track.webMTrackName
        }
        return m_label
    }

    @cxx
    @implementation
    override func language() -> WTF.String {
        if m_language.isNull() {
            m_language = m_track.webMTrackLanguage
        }
        return m_language
    }

    @cxx
    @implementation
    override func trackIndex() -> Int32 {
        m_track.webMTrackIndex
    }

    @cxx
    @implementation
    override func defaultEnabled() -> WebCore.OptionalBool {
        m_track.webMTrackDefaultEnabled
    }

    @cxx
    @implementation
    func codecDelay() -> WebCore.AudioTrackOptionalMediaTime {
        if !m_track.codec_delay.is_present() {
            return .init()
        }
        let nanosecondsPerSecond: UInt32 = 1_000_000_000
        let codecDelay = Int64(truncatingIfNeeded: WebCore.webMElementValue(m_track.codec_delay))
        return .init(WTF.MediaTime(codecDelay, nanosecondsPerSecond, UInt8(WTF.MediaTime.Valid)))
    }

    @cxx
    @implementation
    func setDiscardPadding(_ discardPadding: WTF.MediaTime) {
        m_discardPadding = discardPadding
    }

    @cxx
    @implementation
    func discardPadding() -> WebCore.AudioTrackOptionalMediaTime {
        if m_discardPadding.isInvalid() || m_discardPadding.isLess(than: WTF.MediaTime()) {
            return .init()
        }
        return .init(m_discardPadding)
    }

    @cxx
    @implementation
    func codec() -> WTF.String {
        if let formatDescription = m_formatDescription.get() {
            let codecString = Self.codecString(of: formatDescription)
            if !codecString.isEmpty() {
                return codecString
            }
            return WebCore.webMStringFromFourCC(formatDescription.codecName())
        }
        if !m_track.codec_id.is_present() {
            return emptyWTFString()
        }
        let codecID = WebCore.webMElementValue(m_track.codec_id)
        if codecID == "A_VORBIS" {
            return WTF.String("vorbis")
        }
        if codecID == "A_OPUS" {
            return WTF.String("opus")
        }
        if codecID == "A_PCM/FLOAT/IEEE" {
            return WTF.String("pcm")
        }
        return emptyWTFString()
    }

    // TrackInfo::codecString() returns a reference Swift imports only as a pointer.
    private static func codecString(of formatDescription: WebCore.AudioInfo) -> WTF.String {
        // FIXME: Remove the second spelling when WebKit no longer builds its Swift with Swift 6.4.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        // Safety: copied out while the caller holds the format description.
        unsafe formatDescription.codecString().pointee
        #else
        // Safety: copied out while the caller holds the format description.
        unsafe formatDescription.__codecStringUnsafe().pointee
        #endif
    }

    @cxx
    @implementation
    func sampleRate() -> UInt32 {
        if let formatDescription = m_formatDescription.get() {
            return formatDescription.rate()
        }
        if !m_track.audio.is_present() {
            return 0
        }
        let audio = WebCore.webMElementValue(m_track.audio)
        if audio.sampling_frequency.is_present() {
            // Out-of-range values, undefined in C++, convert as on arm64.
            return UInt32(arm64Truncating: WebCore.webMElementValue(audio.sampling_frequency))
        }
        return 0
    }

    @cxx
    @implementation
    func numberOfChannels() -> UInt32 {
        if let formatDescription = m_formatDescription.get() {
            return formatDescription.channels()
        }
        if !m_track.audio.is_present() {
            return 0
        }
        let audio = WebCore.webMElementValue(m_track.audio)
        if audio.channels.is_present() {
            return UInt32(truncatingIfNeeded: WebCore.webMElementValue(audio.channels))
        }
        return 0
    }

    @cxx
    @implementation
    func updateFormatDescription(_ formatDescription: WebCore.AudioInfoRefArgument) {
        let newDescription = formatDescription.take()
        // TrackInfo's operator==: the descriptions compare by value.
        if let current = m_formatDescription.get(), current == newDescription.ptr() {
            return
        }
        m_formatDescription = .init(newDescription.get())
        updateConfiguration()
    }

    @cxx
    @implementation
    func updateConfiguration() {
        var configuration = WebCore.PlatformAudioTrackConfiguration()
        configuration.codec = codec()
        configuration.sampleRate = sampleRate()
        configuration.numberOfChannels = numberOfChannels()
        setConfiguration(consuming: configuration)
    }
}

#endif
