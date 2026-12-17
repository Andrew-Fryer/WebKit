/*
 * Copyright (C) 2025 Apple Inc. All rights reserved.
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

#include "config.h"
#include "RemoteAudioVideoRendererProxyManager.h"

#if ENABLE(GPU_PROCESS) && ENABLE(VIDEO) && PLATFORM(COCOA)

#include "AudioVideoRendererRemoteMessageReceiverMessages.h"
#include "GPUConnectionToWebProcess.h"
#include "GPUProcess.h"
#include "LayerHostingContext.h"
#include "Logging.h"
#include "RemoteAudioVideoRendererProxyManagerMessages.h"
#include "RemoteMediaSwiftSupport.h"
#include "RemoteVideoFrameObjectHeap.h"
#if ENABLE(LINEAR_MEDIA_PLAYER)
#include "VideoReceiverEndpointManager.h"
#endif
#include <WebCore/AudioVideoRendererAVFObjC.h>
#include <WebCore/MediaPlayerIdentifier.h>
#include <WebCore/MediaSamplesBlock.h>
#include <WebCore/PlatformLayer.h>
#include <WebCore/SharedTimebase.h>

#include <wtf/LoggerHelper.h>
#include <wtf/MachSendRightAnnotated.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/UniqueRef.h>

namespace WebKit {

using namespace WebCore;

WTF_MAKE_TZONE_ALLOCATED_IMPL(RemoteAudioVideoRendererProxyManager);

// AudioVideoRendererAVFObjC's overrides are final, so a call on the renderer as that type binds to them directly, and
// WebCore exports only the ones the handlers call on it. The others, some of them private there, go through the
// AudioVideoRenderer interface, a virtual call, as the C++ handlers did.
static AudioVideoRenderer& audioVideoRendererInterface(AudioVideoRendererAVFObjC& renderer)
{
    return renderer;
}

Ref<RemoteAudioVideoRendererProxyManager> RemoteAudioVideoRendererProxyManager::create(GPUConnectionToWebProcess& connection)
{
    Ref manager = adoptRef(*new RemoteAudioVideoRendererProxyManager(connection));
    manager->m_swiftState = manager->createSwiftState(connection.connection());
    manager->setGPUConnection(connection);
    return manager;
}

RemoteAudioVideoRendererProxyManager::RemoteAudioVideoRendererProxyManager(GPUConnectionToWebProcess& connection)
    : m_videoFrameObjectHeap(connection.videoFrameObjectHeap())
    , m_gpuConnectionToWebProcess(connection)
#if !RELEASE_LOG_DISABLED
    , m_logIdentifier { LoggerHelper::uniqueLogIdentifier() }
    , m_logger { connection.logger() }
#endif
{
}

RemoteAudioVideoRendererProxyManager::~RemoteAudioVideoRendererProxyManager()
{
    ALWAYS_LOG(LOGIDENTIFIER);
    for (auto& keyValuePair : std::exchange(m_renderers, { })) {
        if (RefPtr renderer = keyValuePair.value.renderer)
            renderer->shutdown();
    }
    destroySwiftState(std::exchange(m_swiftState, 0));
}

void RemoteAudioVideoRendererProxyManager::connectionToWebProcessClosed()
{
    ALWAYS_LOG(LOGIDENTIFIER);
    clear();
    for (auto& keyValuePair : std::exchange(m_renderers, { })) {
        if (RefPtr renderer = keyValuePair.value.renderer)
            renderer->shutdown();
    }
}

void RemoteAudioVideoRendererProxyManager::addRenderer(uint64_t identifier, AudioVideoRendererAVFObjC& renderer, HTMLMediaElementIdentifier mediaElementIdentifier, MediaPlayerIdentifier playerIdentifier)
{
#if !ENABLE(LINEAR_MEDIA_PLAYER)
    UNUSED_PARAM(playerIdentifier);
#endif
    m_renderers.set(RemoteAudioVideoRendererIdentifier(identifier), RendererContext {
        .renderer = &renderer,
        .mediaElementIdentifier = mediaElementIdentifier,
#if ENABLE(LINEAR_MEDIA_PLAYER)
        .playerIdentifier = playerIdentifier,
#endif
    });
}

std::optional<FloatRect> RemoteAudioVideoRendererProxyManager::hostedVideoLayerBoundsForTesting(HTMLMediaElementIdentifier mediaElementIdentifier) const
{
    for (auto& context : m_renderers.values()) {
        if (!context.mediaElementIdentifier || *context.mediaElementIdentifier != mediaElementIdentifier)
            continue;
        if (auto bounds = context.layerHostingContextManager.rootLayerBoundsForTesting())
            return bounds;
    }
    return std::nullopt;
}

RemoteAudioVideoRendererProxyManager::RendererContext& RemoteAudioVideoRendererProxyManager::contextFor(uint64_t identifier) LIFETIME_BOUND
{
    auto iterator = m_renderers.find(RemoteAudioVideoRendererIdentifier(identifier));
    RELEASE_ASSERT(iterator != m_renderers.end());
    return iterator->value;
}

AudioVideoRendererAVFObjC* RemoteAudioVideoRendererProxyManager::createRenderer(IPC::SwiftReplyEncoder& encoder)
{
    auto sharedTimebase = SharedTimebase::create();
    std::optional<SharedTimebaseHandle> handle = sharedTimebase ? sharedTimebase->createHandle() : std::nullopt;
    bool hasHandle = !!handle;
    encoder.encodeWithArgumentCoder(WTF::move(handle));
    if (!hasHandle)
        return nullptr;
    Ref rendererAVFObjC = AudioVideoRendererAVFObjC::create(Ref { m_gpuConnectionToWebProcess.get()->logger() }, LoggerHelper::uniqueLogIdentifier(), makeUniqueRefFromNonNullUniquePtr(WTF::move(sharedTimebase)));
    Ref<AudioVideoRenderer> renderer = rendererAVFObjC.copyRef();

    if (m_gpuConnectionToWebProcess.get()->sharedPreferencesForWebProcessValue().videoSoftwareDecodingInContentProcessEnabled)
        renderer->setPreferences({ VideoRendererPreference::RequiresHardwareDecoder });
    return &rendererAVFObjC.leakRef();
}

void RemoteAudioVideoRendererProxyManager::registerNotifications(AudioVideoRendererAVFObjC& rendererAVFObjC, uint64_t identifier)
{
    auto& renderer = audioVideoRendererInterface(rendererAVFObjC);
    renderer.notifyFirstFrameAvailable([weakThis = ThreadSafeWeakPtr { *this }, identifier] {
        if (RefPtr protectedThis = weakThis)
            protectedThis->firstFrameAvailable(identifier);
    });

    renderer.notifyRenderingModeChanged([weakThis = ThreadSafeWeakPtr { *this }, identifier] {
        if (RefPtr protectedThis = weakThis)
            protectedThis->rendereringModeChanged(identifier);
    });

    // The Swift state hears the core's other notifications. These make the renderer listen to its synchronizer's rate and
    // read the size of the video samples it gets.
    renderer.notifyEffectiveRateChanged([](double) { });
    renderer.notifySizeChanged([](const MediaTime&, FloatSize) { });
}

#if ENABLE(LINEAR_MEDIA_PLAYER)
void RemoteAudioVideoRendererProxyManager::setVideoTarget(AudioVideoRendererAVFObjC& renderer, HTMLMediaElementIdentifier mediaElementIdentifier, MediaPlayerIdentifier playerIdentifier)
{
    RetainPtr videoTarget = m_gpuConnectionToWebProcess.get()->videoReceiverEndpointManager().takeVideoTargetForMediaElementIdentifier(mediaElementIdentifier, playerIdentifier);
    audioVideoRendererInterface(renderer).setVideoTarget(videoTarget.get());
}

RefPtr<WebCore::AudioVideoRenderer> RemoteAudioVideoRendererProxyManager::rendererFor(std::optional<MediaPlayerIdentifier> playerIdentifier) const
{
    if (!playerIdentifier)
        return nullptr;

    for (auto& context : m_renderers.values()) {
        if (context.playerIdentifier == playerIdentifier)
            return context.renderer.copyRef();
    }
    return nullptr;
}
#endif

void RemoteAudioVideoRendererProxyManager::sendLayerHostingContextIfNeeded(uint64_t identifier, bool paused, AudioVideoRendererAVFObjC& renderer, bool canShowWhileLocked)
{
    auto& manager = contextFor(identifier).layerHostingContextManager;
    // See webkit.org/b/299655
    SUPPRESS_FORWARD_DECL_ARG if (auto maybeHostingContext = manager.createHostingContextIfNeeded(audioVideoRendererInterface(renderer).platformVideoLayer(), canShowWhileLocked))
        m_gpuConnectionToWebProcess.get()->connection().send(Messages::AudioVideoRendererRemoteMessageReceiver::LayerHostingContextChanged({ .paused = paused }, *maybeHostingContext, manager.videoLayerSize()), RemoteAudioVideoRendererIdentifier(identifier));
}

void RemoteAudioVideoRendererProxyManager::setVideoLayerSizeFenced(uint64_t identifier, AudioVideoRendererAVFObjC& renderer, const FloatSize& size, IPC::CxxDecodedArgument<MachSendRightAnnotated>& argument)
{
    auto sendRightAnnotated = argument.take();
    if (!sendRightAnnotated)
        return;
    contextFor(identifier).layerHostingContextManager.setVideoLayerSizeFenced(size, MachSendRightAnnotated { *sendRightAnnotated }, [&] {
        renderer.setVideoLayerSizeFenced(size, WTF::move(*sendRightAnnotated));
    });
}

bool RemoteAudioVideoRendererProxyManager::hasTrackInfo(const MediaSampleConverter& converter)
{
    return !!converter.currentTrackInfo();
}

// In C++, since Swift could make the converted sample's RefPtr a Ref only with no null check in release builds.
bool RemoteAudioVideoRendererProxyManager::enqueueSample(AudioVideoRendererAVFObjC& renderer, MediaSampleConverter& converter, uint64_t trackIdentifier, IPC::CxxDecodedArgument<MediaSamplesBlock>& block, IPC::CxxDecodedArgument<std::optional<MediaTime>>& minimumPresentationTime)
{
    auto samplesBlock = block.take();
    if (!samplesBlock)
        return false;
    RefPtr mediaSample = converter.convert(WTF::move(*samplesBlock));
    if (!mediaSample)
        return false;
    AudioVideoRenderer::TrackIdentifier track { trackIdentifier };
    renderer.enqueueSample(track, mediaSample.releaseNonNull(), minimumPresentationTime.take().value_or(std::nullopt));
    return audioVideoRendererInterface(renderer).isReadyForMoreSamples(track);
}

std::optional<RemoteVideoFrameProxy::Properties> RemoteAudioVideoRendererProxyManager::takeCurrentVideoFrame(AudioVideoRendererAVFObjC& renderer, IPC::CxxDecodedArgument<RemoteVideoFrameReference>& reference) const
{
    auto frameReference = reference.take();
    RefPtr videoFrame = renderer.currentVideoFrame();
    if (!frameReference || !videoFrame)
        return std::nullopt;
    auto result = RemoteVideoFrameProxy::properties(*videoFrame);
    m_videoFrameObjectHeap->add(WTF::move(*frameReference), videoFrame.releaseNonNull());
    return result;
}

void RemoteAudioVideoRendererProxyManager::encodeCurrentBitmapImageReply(IPC::SwiftReplyEncoder& encoder, const BitmapImageResult& result)
{
    encoder.encodeWithArgumentCoder(result ? protect(*result)->createHandle() : std::nullopt);
}

#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
void RemoteAudioVideoRendererProxyManager::setLegacyCDMSession(AudioVideoRendererAVFObjC& renderer, IPC::CxxDecodedArgument<std::optional<RemoteLegacyCDMSessionIdentifier>>& argument)
{
    auto takenInstanceId = argument.take();
    if (!takenInstanceId)
        return;
    auto& instanceId = *takenInstanceId;
    if (!instanceId) {
        audioVideoRendererInterface(renderer).setCDMSession(nullptr);
        return;
    }
    if (RefPtr cdmSession = m_gpuConnectionToWebProcess.get()->legacyCDMSession(instanceId->toUInt64()))
        audioVideoRendererInterface(renderer).setCDMSession(protect(cdmSession->session()).get());
    else
        ALWAYS_LOG(LOGIDENTIFIER, "Unable to find LegacyCDMSession: ", instanceId->loggingString());
}
#endif

#if ENABLE(ENCRYPTED_MEDIA)
void RemoteAudioVideoRendererProxyManager::setCDMInstance(AudioVideoRendererAVFObjC& renderer, IPC::CxxDecodedArgument<std::optional<RemoteCDMInstanceIdentifier>>& argument)
{
    auto takenInstanceId = argument.take();
    if (!takenInstanceId)
        return;
    auto& instanceId = *takenInstanceId;
    if (!instanceId) {
        audioVideoRendererInterface(renderer).setCDMInstance(nullptr);
        return;
    }
#if ENABLE(GPU_PROCESS_CDM_SWIFT)
    Ref connection = m_gpuConnectionToWebProcess.get();
    if (RefPtr instance = connection->cdmInstance(instanceId->toUInt64())) {
        audioVideoRendererInterface(renderer).setCDMInstance(instance.get());
        return;
    }
    // A ClearKey instance, which has no C++ instance: the renderers only decrypt with FairPlay Streaming's.
    if (connection->hasCDMInstance(instanceId->toUInt64())) {
        audioVideoRendererInterface(renderer).setCDMInstance(nullptr);
        return;
    }
#endif
    ALWAYS_LOG(LOGIDENTIFIER, "Unable to find CDMInstance: ", instanceId->loggingString());
}
#endif

// The C++ handlers' ALWAYS_LOG arguments, which Swift's log lines pass on unchanged.
template<typename... Arguments>
void RemoteAudioVideoRendererProxyManager::logAlwaysFor(const String& function, const Arguments&... arguments) const
{
#if !RELEASE_LOG_DISABLED
    m_logger->logAlways(logChannel(), Logger::LogSiteIdentifier(logClassName(), function.ascii().data(), logIdentifier()), arguments...);
#else
    UNUSED_PARAM(function);
    (UNUSED_PARAM(arguments), ...);
#endif
}

void RemoteAudioVideoRendererProxyManager::logAlways(const String& function, const String& identifier) const
{
    logAlwaysFor(function, identifier);
}

void RemoteAudioVideoRendererProxyManager::logAlways(const String& function, uint64_t identifier) const
{
    logAlwaysFor(function, identifier);
}

void RemoteAudioVideoRendererProxyManager::logAlways(const String& function, const String& identifier, const FloatSize& size) const
{
    logAlwaysFor(function, identifier, size.width(), "x", size.height());
}

void RemoteAudioVideoRendererProxyManager::logAlwaysWithSizeLabel(const String& function, const String& identifier, const FloatSize& size) const
{
    logAlwaysFor(function, identifier, ", size: ", size.width(), "x", size.height());
}

#if !RELEASE_LOG_DISABLED
WTFLogChannel& RemoteAudioVideoRendererProxyManager::logChannel() const
{
    return WebKit2LogMedia;
}
#endif

} // namespace WebKit

#endif
