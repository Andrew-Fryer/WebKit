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

import WebCore_Private.Core.MediaSourceSwiftTypes
import WebCore_Private.Core.SourceBufferParserWebM
import WebCore_Private.Core.VideoTrackPrivateWebM

extension WebCore.VideoTrackPrivateWebM {
    @cxx
    @implementation
    func updateFormatDescription(_ formatDescription: WebCore.VideoInfoRefArgument) {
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
    override func id() -> WebCore.TrackID {
        m_track.webMTrackID
    }

    @cxx
    @implementation
    override func defaultEnabled() -> WebCore.OptionalBool {
        m_track.webMTrackDefaultEnabled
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
        if codecID == "V_VP9" {
            return WTF.String("vp09")
        }
        if codecID == "V_VP8" {
            return WTF.String("vp08")
        }
        if codecID == "V_MPEG4/ISO/AVC" {
            return WTF.String("h264")
        }
        return emptyWTFString()
    }

    // TrackInfo::codecString() returns a reference Swift imports only as a pointer.
    private static func codecString(of formatDescription: WebCore.VideoInfo) -> WTF.String {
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
    func width() -> UInt32 {
        if let formatDescription = m_formatDescription.get() {
            // Out-of-range values, undefined in C++, convert as on arm64.
            return UInt32(arm64Truncating: formatDescription.size().width())
        }
        if !m_track.video.is_present() {
            return 0
        }
        let video = WebCore.webMElementValue(m_track.video)
        if video.display_width.is_present() {
            return UInt32(truncatingIfNeeded: WebCore.webMElementValue(video.display_width))
        }
        if video.pixel_width.is_present() {
            return UInt32(truncatingIfNeeded: WebCore.webMElementValue(video.pixel_width))
        }
        return 0
    }

    @cxx
    @implementation
    func height() -> UInt32 {
        if let formatDescription = m_formatDescription.get() {
            // Out-of-range values, undefined in C++, convert as on arm64.
            return UInt32(arm64Truncating: formatDescription.size().height())
        }
        if !m_track.video.is_present() {
            return 0
        }
        let video = WebCore.webMElementValue(m_track.video)
        if video.display_height.is_present() {
            return UInt32(truncatingIfNeeded: WebCore.webMElementValue(video.display_height))
        }
        if video.pixel_height.is_present() {
            return UInt32(truncatingIfNeeded: WebCore.webMElementValue(video.pixel_height))
        }
        return 0
    }

    @cxx
    @implementation
    func hasAlpha() -> Bool {
        m_track.video.is_present() && WebCore.webMElementValue(WebCore.webMElementValue(m_track.video).alpha_mode) != 0
    }

    @cxx
    @implementation
    func framerate() -> Double {
        if !m_track.video.is_present() {
            return 0
        }
        let video = WebCore.webMElementValue(m_track.video)
        if video.frame_rate.is_present() {
            return WebCore.webMElementValue(video.frame_rate)
        }
        if m_track.default_duration.is_present() {
            let nanosecondsPerSecond = 1_000_000_000.0
            return nanosecondsPerSecond / Double(WebCore.webMElementValue(m_track.default_duration))
        }
        return 0
    }

    @cxx
    @implementation
    func colorSpace() -> WebCore.PlatformVideoColorSpace {
        if let formatDescription = m_formatDescription.get() {
            return formatDescription.colorSpace()
        }
        return .init()
    }

    @cxx
    @implementation
    func updateConfiguration() {
        var configuration = WebCore.PlatformVideoTrackConfiguration()
        configuration.codec = codec()
        configuration.width = width()
        configuration.height = height()
        configuration.colorSpace = colorSpace()
        configuration.framerate = framerate()
        setConfiguration(consuming: configuration)
    }
}

#endif
