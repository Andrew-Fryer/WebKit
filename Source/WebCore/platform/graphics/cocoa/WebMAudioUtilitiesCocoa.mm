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

#import "config.h"
#import "WebMAudioUtilitiesCocoa.h"

#if PLATFORM(COCOA)

#import "SharedBuffer.h"
#import "TrackInfo.h"
#import <AudioToolbox/AudioCodec.h>
#import <AudioToolbox/AudioComponent.h>
#import <AudioToolbox/AudioFormat.h>
#import <dlfcn.h>
#import <pal/cf/AudioToolboxSoftLink.h>

#if ENABLE(OPUS)
// FIXME: Remove these when WebCore's Swift module imports libwebrtc's opus_defines.h, so WebMAudioUtilitiesCocoa.swift can name its constants.
#import <libwebrtc/opus_defines.h>
static_assert(OPUS_APPLICATION_AUDIO == 2049);
static_assert(OPUS_BANDWIDTH_NARROWBAND == 1101);
static_assert(OPUS_BANDWIDTH_MEDIUMBAND == 1102);
static_assert(OPUS_BANDWIDTH_WIDEBAND == 1103);
static_assert(OPUS_BANDWIDTH_SUPERWIDEBAND == 1104);
static_assert(OPUS_BANDWIDTH_FULLBAND == 1105);
#endif

namespace WebCore {

bool registerAudioDecoderFactory(AudioDecoderKind kind)
{
    auto decoderName = kind == AudioDecoderKind::Opus ? "ACOpusDecoderFactory"_s : "ACVorbisDecoderFactory"_s;
    OSType decoderType = kind == AudioDecoderKind::Opus ? kAudioFormatOpus : 'vorb';
    AudioComponentDescription desc { kAudioDecoderComponentType, decoderType, 'appl', kAudioComponentFlag_SandboxSafe, 0 };
    AudioComponent comp = PAL::AudioComponentFindNext(0, &desc);
    if (comp)
        return true; // Already registered.

#if PLATFORM(MAC)
    constexpr char audioComponentsDylib[] = "/System/Library/Components/AudioCodecs.component/Contents/MacOS/AudioCodecs";
    void *handle = dlopen(audioComponentsDylib, RTLD_LAZY | RTLD_LOCAL);
    if (!handle)
        return false;

    AudioComponentFactoryFunction decoderFactory = reinterpret_cast<AudioComponentFactoryFunction>(dlsym(handle, decoderName.characters()));
    if (!decoderFactory)
        return false;

    if (!AudioComponentRegister(&desc, CFSTR(""), 0, decoderFactory)) {
        dlclose(handle);
        return false;
    }

    return true;
#else
    UNUSED_PARAM(decoderName);
    return false;
#endif
}

#if ENABLE(VORBIS) || ENABLE(OPUS)
static RefPtr<AudioInfo> createAudioInfoForFormat(OSType formatID, Vector<uint8_t>&& magicCookie)
{
    auto format = audioFormatForCookieImpl(formatID, { magicCookie.span() });
    if (!format.valid)
        return nullptr;

    return AudioInfo::create({
        {
            .codecName = formatID
        }, {
            .rate = format.rate,
            .channels = format.channels,
            .framesPerPacket = format.framesPerPacket,
            .bitDepth = 16,
            .cookieData = SharedBuffer::create(WTF::move(magicCookie))
        }
    });
}
#endif

std::optional<OpusCookieContents> parseOpusPrivateData(std::span<const uint8_t> codecPrivateData, std::span<const uint8_t> frameData)
{
#if ENABLE(OPUS)
    auto result = parseOpusPrivateDataImpl({ codecPrivateData }, { frameData });
    if (!result.valid)
        return { };

#if HAVE(AUDIOFORMATPROPERTY_VARIABLEPACKET_SUPPORTED)
    result.cookie.cookieData = SharedBuffer::create(codecPrivateData);
#endif
    return WTF::move(result.cookie);
#else
    UNUSED_PARAM(codecPrivateData);
    UNUSED_PARAM(frameData);
    return { };
#endif
}

#if ENABLE(OPUS)
static Vector<uint8_t> cookieFromOpusCookieContents(const OpusCookieContents& cookie)
{
#if HAVE(AUDIOFORMATPROPERTY_VARIABLEPACKET_SUPPORTED)
    return { Ref { *cookie.cookieData }->span() };
#else
    return cookieFromOpusCookieContentsImpl(cookie);
#endif
}
#endif

RefPtr<AudioInfo> createOpusAudioInfo(const OpusCookieContents& cookieContents)
{
#if ENABLE(OPUS)
    if (!isOpusDecoderAvailable())
        return nullptr;

    auto cookieData = cookieFromOpusCookieContents(cookieContents);
    if (!cookieData.size())
        return nullptr;

    return createAudioInfoForFormat(kAudioFormatOpus, WTF::move(cookieData));
#else
    UNUSED_PARAM(cookieContents);
    return nullptr;
#endif
}

Vector<uint8_t> createOpusPrivateData(const AudioStreamBasicDescription& description, uint16_t preSkip)
{
    ASSERT(description.mChannelsPerFrame <= 2);
    return createOpusPrivateDataImpl(description.mSampleRate, description.mChannelsPerFrame, preSkip);
}

#if ENABLE(VORBIS)
#if !defined(WEBCORE_kAudioFormatVorbis_DEFINED)
#define WEBCORE_kAudioFormatVorbis_DEFINED
static constexpr uint32_t kAudioFormatVorbis = 'vorb';
#endif
#endif

RefPtr<AudioInfo> createVorbisAudioInfo(std::span<const uint8_t> privateData)
{
#if ENABLE(VORBIS)
    if (!isVorbisDecoderAvailable())
        return nullptr;

    Vector<uint8_t> cookieData = cookieFromVorbisCodecPrivateImpl({ privateData });
    if (!cookieData.size())
        return nullptr;

    return createAudioInfoForFormat(kAudioFormatVorbis, WTF::move(cookieData));
#else
    UNUSED_PARAM(privateData);
    return nullptr;
#endif
}

} // namespace WebCore

#endif // PLATFORM(COCOA)
