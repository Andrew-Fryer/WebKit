/*
 * Copyright (C) 2013 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#import "config.h"
#import "MediaSourcePrivateAVFObjC.h"

#if ENABLE(MEDIA_SOURCE) && USE(AVFOUNDATION)

#import "ContentType.h"
#import "Logging.h"
#import "MediaPlayerPrivateMediaSourceAVFObjC.h"
#import "MediaSourcePrivateClient.h"
#import "MediaStrategy.h"
#import "PlatformStrategies.h"
#import "SourceBufferParserAVFObjC.h"
#import "SourceBufferPrivateAVFObjC.h"

namespace WebCore {

#pragma mark -
#pragma mark MediaSourcePrivateAVFObjC

WorkQueue& MediaSourcePrivateAVFObjC::queueSingleton()
{
    static std::once_flag onceKey;
    static LazyNeverDestroyed<Ref<WorkQueue>> workQueue;
    std::call_once(onceKey, [] {
        workQueue.construct(hasPlatformStrategies() && platformStrategies()->mediaStrategy()->hasThreadSafeMediaSourceSupport() ? WorkQueue::create("MediaSourcePrivateAVFObjC"_s) : Ref { WorkQueue::mainSingleton() });
    });
    return workQueue.get();
}

Ref<MediaSourcePrivateAVFObjC> MediaSourcePrivateAVFObjC::create(MediaPlayerPrivateMediaSourceAVFObjC& parent, MediaSourcePrivateClient& client)
{
    auto mediaSourcePrivate = adoptRef(*new MediaSourcePrivateAVFObjC(parent, client));
    client.setPrivateAndOpen(mediaSourcePrivate.copyRef());
    return mediaSourcePrivate;
}

MediaSourcePrivateAVFObjC::MediaSourcePrivateAVFObjC(MediaPlayerPrivateMediaSourceAVFObjC& parent, MediaSourcePrivateClient& client)
    : MediaSourcePrivate(client, queueSingleton())
    , m_player(parent)
    , m_renderer(parent.audioVideoRenderer())
#if !RELEASE_LOG_DISABLED
    , m_logger(parent.mediaPlayerLogger())
    , m_logIdentifier(parent.mediaPlayerLogIdentifier())
#endif
{
    ALWAYS_LOG(LOGIDENTIFIER);
#if !RELEASE_LOG_DISABLED
    client.setLogIdentifier(m_logIdentifier);
#endif
}

MediaSourcePrivateAVFObjC::~MediaSourcePrivateAVFObjC()
{
    ALWAYS_LOG(LOGIDENTIFIER);
}

// FIXME: Move this to Swift when MediaPlayerPrivateInterface is a foreign reference type.
void MediaSourcePrivateAVFObjC::setPlayer(MediaPlayerPrivateInterface* player)
{
    assertIsMainThread();
    RefPtr newPlayer = downcast<MediaPlayerPrivateMediaSourceAVFObjC>(player);
    ASSERT(newPlayer);
    m_player = newPlayer.copyRef();
    Ref renderer = newPlayer->audioVideoRenderer();
    m_renderer = renderer.get();
    ensureOnDispatcher([protectedThis = Ref { *this }, renderer = WTF::move(renderer)] {
        for (Ref sourceBuffer : protectedThis->sourceBuffers())
            downcast<SourceBufferPrivateAVFObjC>(sourceBuffer).setAudioVideoRenderer(renderer);
    });
}

// FIXME: (rdar://170854276) Swift cannot spell a class template specialization (the RefPtr<SourceBufferPrivate>& out parameter); this goes when it can.
MediaSourcePrivate::AddStatus MediaSourcePrivateAVFObjC::addSourceBuffer(const ContentType& contentType, const MediaSourceConfiguration& configuration, RefPtr<SourceBufferPrivate>& outPrivate)
{
    DEBUG_LOG(LOGIDENTIFIER, contentType);

    RefPtr renderer = m_renderer.get();
    if (!renderer)
        return AddStatus::InvalidState;

    RefPtr parser = SourceBufferParser::create(contentType, configuration);
    if (!parser)
        return AddStatus::NotSupported;
#if !RELEASE_LOG_DISABLED
    parser->setLogger(m_logger, m_logIdentifier);
#endif

    Ref newSourceBuffer = SourceBufferPrivateAVFObjC::create(*this, configuration, parser.releaseNonNull(), renderer.releaseNonNull());
    newSourceBuffer->setResourceOwner(m_resourceOwner);
    outPrivate = newSourceBuffer.copyRef();
    newSourceBuffer->setMediaSourceDuration(duration());
    {
        Locker locker { m_lock };
        m_sourceBuffers.append(WTF::move(newSourceBuffer));
    }
    return AddStatus::Ok;
}

// FIXME: Move this to Swift when MediaPlayerPrivateInterface is a foreign reference type.
RefPtr<MediaPlayerPrivateInterface> MediaSourcePrivateAVFObjC::player() const
{
    assertIsMainThread();
    return m_player.get();
}

#if !RELEASE_LOG_DISABLED
WTFLogChannel& MediaSourcePrivateAVFObjC::logChannel() const
{
    return LogMediaSource;
}
#endif

void MediaSourcePrivateAVFObjC::assignSourceBufferWithSelectedVideoForSwift(SourceBufferPrivateAVFObjC* sourceBuffer)
{
    assertIsCurrent(m_dispatcher.get());
    m_sourceBufferWithSelectedVideo = sourceBuffer;
}

bool MediaSourcePrivateAVFObjC::isSourceBufferWithSelectedVideoForSwift(SourceBufferPrivate& sourceBuffer) const
{
    assertIsCurrent(m_dispatcher.get());
    return downcast<SourceBufferPrivateAVFObjC>(&sourceBuffer) == m_sourceBufferWithSelectedVideo.get().get();
}

SourceBufferPrivateAVFObjC& MediaSourcePrivateAVFObjC::downcastSourceBufferForSwift(SourceBufferPrivate& sourceBuffer)
{
    return downcast<SourceBufferPrivateAVFObjC>(sourceBuffer);
}

void MediaSourcePrivateAVFObjC::bufferedChanged(PlatformTimeRanges&& buffered)
{
    MediaSourcePrivate::bufferedChanged(WTF::move(buffered));
    callOnMainThreadWithPlayer([](auto& player) {
        player.bufferedChanged();
    });
}

}

#endif // ENABLE(MEDIA_SOURCE) && USE(AVFOUNDATION)
