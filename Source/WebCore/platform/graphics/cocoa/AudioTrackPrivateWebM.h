/*
 * Copyright (C) 2020 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#if ENABLE(MEDIA_SOURCE)

#include <WebCore/AudioTrackPrivate.h>
#include <webm/dom_types.h>
#include <wtf/RefCountable.h>
#include <wtf/TZoneMalloc.h>

namespace WebCore {

class AudioInfo;

// FIXME: (rdar://170854276) Swift cannot spell a class template specialization; these aliases go when it can.
using AudioTrackOptionalMediaTime = std::optional<MediaTime>;
using AudioInfoRefArgument = WTF::MoveOnlyArgument<Ref<AudioInfo>>;

class AudioTrackPrivateWebM final : public AudioTrackPrivate {
    WTF_MAKE_TZONE_ALLOCATED(AudioTrackPrivateWebM);
public:
    static Ref<AudioTrackPrivateWebM> create(webm::TrackEntry&&);
    // FIXME: (rdar://192229165) A Swift @cxx @implementation that is a class's key function leaves the vtable's implicit destructor undefined, so this destructor stays out of line in C++.
    virtual ~AudioTrackPrivateWebM();

    TrackID id() const final;
    String label() const final;
    String language() const final;
    int trackIndex() const final;
    std::optional<bool> defaultEnabled() const final;
    NODELETE std::optional<MediaTime> codecDelay() const;
    NODELETE void setDiscardPadding(MediaTime);
    NODELETE std::optional<MediaTime> discardPadding() const;

private:
    AudioTrackPrivateWebM(webm::TrackEntry&&);

    String codec() const;
    NODELETE uint32_t sampleRate() const;
    NODELETE uint32_t numberOfChannels() const;
    void setFormatDescription(Ref<AudioInfo>&&) final;
    void updateFormatDescription(AudioInfoRefArgument);
    void updateConfiguration();

    webm::TrackEntry m_track;
    RefPtr<AudioInfo> m_formatDescription;
    MediaTime m_discardPadding { MediaTime::invalidTime() };
    mutable String m_label;
    mutable String m_language;
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref) SWIFT_PRIVATE_FILEID("WebCore/AudioTrackPrivateWebM.swift");

}

#endif // ENABLE(MEDIA_SOURCE)
