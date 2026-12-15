/*
 * Copyright (C) 2019-2025 Apple Inc. All rights reserved.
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
#include "GPUConnectionToWebProcess.h"

#if ENABLE(GPU_PROCESS)

#include "GPUConnectionToWebProcessMessages.h"
#include "GPUProcess.h"
#include "GPUProcessConnectionInfo.h"
#include "GPUProcessConnectionMessages.h"
#include "GPUProcessConnectionParameters.h"
#include "GPUProcessMediaCodecCapabilities.h"
#include "GPUProcessProxyMessages.h"
#include "LibWebRTCCodecsProxyMessages.h"
#include "Logging.h"
#include "MediaOverridesForTesting.h"
#include "MessageSenderInlines.h"
#include "RemoteGPUMessages.h"
#include "RemoteMediaPlayerManagerProxy.h"
#include "RemoteMediaPlayerProxy.h"
#include "RemoteRenderingBackend.h"
#include "RemoteSampleBufferDisplayLayerManagerMessages.h"
#include "RemoteSampleBufferDisplayLayerMessages.h"
#include "RemoteSharedResourceCache.h"
#include <WebCore/MediaPlayer.h>
#include <WebCore/NowPlayingManager.h>
#include <WebCore/RemoteCommandListener.h>
#include <wtf/TZoneMallocInlines.h>

#if PLATFORM(IOS_FAMILY)
#include <WebCore/MediaSessionManagerIOS.h>
#endif
#if ENABLE(VIDEO) && PLATFORM(COCOA)
#include "RemoteAudioVideoRendererProxyManager.h"
#include "RemoteAudioVideoRendererProxyManagerMessages.h"
#endif

#if ENABLE(WEBGL)
#include "RemoteGraphicsContextGLResources.h"
#include "RemoteGraphicsContextGLShims.h"
#include "RemoteGraphicsContextGLMessages.h"
#include "RemoteGraphicsContextGLResourcesMessages.h"
#endif

#if PLATFORM(IOS_FAMILY)
#include "RemoteMediaSessionHelperProxy.h"
#endif

#if PLATFORM(COCOA)
#include <WebCore/SystemBattery.h>
#endif

#if ENABLE(AV1) && PLATFORM(COCOA)
#include <WebCore/AV1UtilitiesCocoa.h>
#endif

#if ENABLE(VP9) && PLATFORM(COCOA)
#include <WebCore/VP9UtilitiesCocoa.h>
#endif
#if (ENABLE(OPUS) || ENABLE(VORBIS)) && PLATFORM(COCOA)
#include <WebCore/WebMAudioUtilitiesCocoa.h>
#endif

#if PLATFORM(MAC) && ENABLE(MEDIA_STREAM)
#include <WebCore/CoreAudioCaptureUnit.h>
#endif

#if PLATFORM(COCOA) && ENABLE(MEDIA_STREAM)
#include <WebCore/AudioMediaStreamTrackRenderer.h>
#include <WebCore/AudioSession.h>
#endif

#if ENABLE(WEB_AUDIO) && PLATFORM(IOS_FAMILY) && HAVE(SPATIAL_AUDIO_EXPERIENCE)
#include <WebCore/AudioOutputUnit.h>
#include <WebCore/SpatialAudioExperienceHelper.h>
#endif

#if ENABLE(MEDIA_STREAM)
#include <WebCore/SecurityOrigin.h>
#endif

#if USE(GRAPHICS_LAYER_WC)
#include "RemoteWCLayerTreeHost.h"
#include "WCContentBufferManager.h"
#include "WCRemoteFrameHostLayerManager.h"
#endif

#if ENABLE(VIDEO)
#include "RemoteVideoFrameObjectHeap.h"
#endif

#if ENABLE(LINEAR_MEDIA_PLAYER)
#include "VideoReceiverEndpointManager.h"
#include <wtf/LazyUniqueRef.h>
#endif

#if HAVE(VISIBILITY_PROPAGATION_VIEW)
#include "LayerHostingContext.h"
#endif

#define MESSAGE_CHECK(assertion) MESSAGE_CHECK_BASE(assertion, m_connection)

namespace WebKit {
using namespace WebCore;

Ref<GPUConnectionToWebProcess> GPUConnectionToWebProcess::create(GPUProcess& gpuProcess, WebCore::ProcessIdentifier webProcessIdentifier, PAL::SessionID sessionID, IPC::Connection::Handle&& connectionHandle, GPUProcessConnectionParameters&& parameters)
{
    return adoptRef(*new GPUConnectionToWebProcess(gpuProcess, webProcessIdentifier, sessionID, WTF::move(connectionHandle), WTF::move(parameters)));
}

GPUConnectionToWebProcess::GPUConnectionToWebProcess(GPUProcess& gpuProcess, WebCore::ProcessIdentifier webProcessIdentifier, PAL::SessionID sessionID, IPC::Connection::Handle&& connectionHandle, GPUProcessConnectionParameters&& parameters)
    : m_connection(IPC::Connection::createClientConnection(IPC::Connection::Identifier { WTF::move(connectionHandle) }))
    , m_gpuProcess(gpuProcess)
    , m_webProcessIdentifier(webProcessIdentifier)
    , m_webProcessIdentity(isMemoryAttributionDisabled() ? ProcessIdentity { } : WTF::move(parameters.webProcessIdentity))
#if ENABLE(VIDEO)
    , m_remoteMediaPlayerManagerProxy(RemoteMediaPlayerManagerProxy::create(*this))
#endif
#if ENABLE(LINEAR_MEDIA_PLAYER)
    , m_videoReceiverEndpointManager([](GPUConnectionToWebProcess& connection, auto& ref) {
        ref.set(makeUniqueRef<VideoReceiverEndpointManager>(connection));
    })
#endif
    , m_sessionID(sessionID)
#if ENABLE(MEDIA_STREAM)
    , m_captureOrigin(SecurityOrigin::createOpaque())
#endif
#if ENABLE(VIDEO)
    , m_videoFrameObjectHeap(RemoteVideoFrameObjectHeap::create(m_connection.get()))
#endif
#if HAVE(AUDIT_TOKEN)
    , m_presentingApplicationAuditTokens(WTF::move(parameters.presentingApplicationAuditTokens))
#endif
#if PLATFORM(COCOA)
    , m_applicationBundleIdentifier(parameters.applicationBundleIdentifier)
#endif
    , m_isLockdownModeEnabled(parameters.isLockdownModeEnabled)
#if ENABLE(IPC_TESTING_API)
    , m_ipcTester(IPCTester::create())
#endif
    , m_sharedPreferencesForWebProcess(WTF::move(parameters.sharedPreferencesForWebProcess))
{
    RELEASE_ASSERT(RunLoop::isMain());

    m_swiftState = createSwiftState(m_webProcessIdentifier.toUInt64(), m_isLockdownModeEnabled);

#if PLATFORM(COCOA) && USE(LIBWEBRTC)
    Ref codecsQueue = gpuProcess.libWebRTCCodecsQueue();
    Ref libWebRTCCodecsProxy = swiftCreateLibWebRTCCodecsProxy(videoFrameObjectHeap(), m_webProcessIdentity, !!m_webProcessIdentity, codecsQueue->dispatchQueue());
    libWebRTCCodecsProxy->updateSharedPreferences(m_sharedPreferencesForWebProcess);
    libWebRTCCodecsProxy->startReceivingMessages(m_connection, codecsQueue);
    m_libWebRTCCodecsProxy = WTF::move(libWebRTCCodecsProxy);
#endif

#if PLATFORM(COCOA) && ENABLE(MEDIA_STREAM)
    Ref sampleBufferDisplayLayerQueue = gpuProcess.videoMediaStreamTrackRendererQueue();
    Ref sampleBufferDisplayLayerManager = swiftCreateSampleBufferDisplayLayerManager(videoFrameObjectHeap(), m_webProcessIdentity, !!m_webProcessIdentity, sampleBufferDisplayLayerQueue->dispatchQueue());
    Ref sampleBufferDisplayLayers = swiftSampleBufferDisplayLayerForwarder();
    sampleBufferDisplayLayers->updateSharedPreferences(m_sharedPreferencesForWebProcess);
    sampleBufferDisplayLayerManager->updateSharedPreferences(m_sharedPreferencesForWebProcess);
    sampleBufferDisplayLayers->startReceivingMessages(m_connection, sampleBufferDisplayLayerQueue);
    sampleBufferDisplayLayerManager->startReceivingMessages(m_connection, sampleBufferDisplayLayerQueue);
    m_sampleBufferDisplayLayers = WTF::move(sampleBufferDisplayLayers);
    m_sampleBufferDisplayLayerManager = WTF::move(sampleBufferDisplayLayerManager);
#endif

    // This must be called before any media playback function is invoked.
    enableMediaPlaybackIfNecessary();

    // Use this flag to force synchronous messages to be treated as asynchronous messages in the WebProcess.
    // Otherwise, the WebProcess would process incoming synchronous IPC while waiting for a synchronous IPC
    // reply from the GPU process, which would be unsafe.
    Ref connection = m_connection;
    connection->setOnlySendMessagesAsDispatchWhenWaitingForSyncReplyWhenProcessingSuchAMessage(true);
    connection->open(*this);

    auto capabilities = parameters.mediaCodecCapabilities.value_or(GPUProcessMediaCodecCapabilities {
#if ENABLE(VP9)
        .hasVP9HardwareDecoder = WebCore::vp9HardwareDecoderAvailableInProcess(),
#endif
#if ENABLE(AV1)
        .hasAV1HardwareDecoder = WebCore::av1HardwareDecoderAvailableInProcess(),
#endif
#if PLATFORM(COCOA)
#if ENABLE(OPUS)
        .hasOpusDecoder = WebCore::isOpusDecoderAvailable(),
#endif
#if ENABLE(VORBIS)
        .hasVorbisDecoder = WebCore::isVorbisDecoderAvailable()
#endif
#endif
    });

    if (!parameters.mediaCodecCapabilities)
        gpuProcess.send(Messages::GPUProcessProxy::SetMediaCodecCapabilities(capabilities));

    GPUProcessConnectionInfo info {
#if HAVE(AUDIT_TOKEN)
        .auditToken = protect(gpuProcess.parentProcessConnection())->getAuditToken(),
#endif
        .mediaCodecCapabilities = capabilities
    };
    m_connection->send(Messages::GPUProcessConnection::DidInitialize(info), 0);
    ++gObjectCountForTesting;
}

GPUConnectionToWebProcess::~GPUConnectionToWebProcess()
{
    RELEASE_ASSERT(RunLoop::isMain());

    m_connection->invalidate();

#if PLATFORM(COCOA) && ENABLE(MEDIA_STREAM)
    if (std::exchange(m_sampleBufferDisplayLayers, nullptr))
        m_connection->removeWorkQueueMessageReceiver(Messages::RemoteSampleBufferDisplayLayer::messageReceiverName());
    if (std::exchange(m_sampleBufferDisplayLayerManager, nullptr))
        m_connection->removeWorkQueueMessageReceiver(Messages::RemoteSampleBufferDisplayLayerManager::messageReceiverName());
#endif

#if PLATFORM(COCOA) && USE(LIBWEBRTC)
    stopLibWebRTCCodecsProxy();
#endif
    destroySwiftState(std::exchange(m_swiftState, 0));

    --gObjectCountForTesting;
}

Ref<RemoteSharedResourceCache> GPUConnectionToWebProcess::sharedResourceCache()
{
    if (!m_sharedResourceCache)
        lazyInitialize(m_sharedResourceCache, RemoteSharedResourceCache::create(*this));
    return *m_sharedResourceCache;
}

uint64_t GPUConnectionToWebProcess::gObjectCountForTesting = 0;

#if USE(GRAPHICS_LAYER_WC)
void GPUConnectionToWebProcess::closeWCResources()
{
    remoteGraphicsStreamWorkQueue().dispatch([webProcessIdentifier = m_webProcessIdentifier] {
#if ENABLE(WEBGL)
        WCContentBufferManager::singleton().removeAllContentBuffersForProcess(webProcessIdentifier);
#endif
        WCRemoteFrameHostLayerManager::singleton().removeAllLayersForProcess(webProcessIdentifier);
    });
}
#endif

#if HAVE(VISIBILITY_PROPAGATION_VIEW)
void GPUConnectionToWebProcess::createVisibilityPropagationContextForPage(WebPageProxyIdentifier pageProxyID, WebCore::PageIdentifier pageID, bool canShowWhileLocked)
{
    auto contextForVisibilityPropagation = LayerHostingContext::create({ canShowWhileLocked });
    RELEASE_LOG(Process, "GPUConnectionToWebProcess::createVisibilityPropagationContextForPage: pageProxyID=%" PRIu64 ", webPageID=%" PRIu64 ", contextID=%u", pageProxyID.toUInt64(), pageID.toUInt64(), contextForVisibilityPropagation->contextID());
    gpuProcess().send(Messages::GPUProcessProxy::DidCreateContextForVisibilityPropagation(pageProxyID, pageID, contextForVisibilityPropagation->contextID()));
    m_visibilityPropagationContexts.add(std::make_pair(pageProxyID, pageID), WTF::move(contextForVisibilityPropagation));
}

void GPUConnectionToWebProcess::destroyVisibilityPropagationContextForPage(WebPageProxyIdentifier pageProxyID, WebCore::PageIdentifier pageID)
{
    RELEASE_LOG(Process, "GPUConnectionToWebProcess::destroyVisibilityPropagationContextForPage: pageProxyID=%" PRIu64 ", webPageID=%" PRIu64, pageProxyID.toUInt64(), pageID.toUInt64());

    auto key = std::make_pair(pageProxyID, pageID);
    ASSERT(m_visibilityPropagationContexts.contains(key));
    m_visibilityPropagationContexts.remove(key);
}
#endif

#if USE(GRAPHICS_LAYER_WC)
void GPUConnectionToWebProcess::createWCLayerTreeHost(WebKit::WCLayerTreeHostIdentifier identifier, uint64_t nativeWindow, bool usesOffscreenRendering)
{
    auto addResult = m_remoteWCLayerTreeHostMap.add(identifier, RemoteWCLayerTreeHost::create(*this, WTF::move(identifier), nativeWindow, usesOffscreenRendering));
    ASSERT_UNUSED(addResult, addResult.isNewEntry);
}

void GPUConnectionToWebProcess::releaseWCLayerTreeHost(WebKit::WCLayerTreeHostIdentifier identifier)
{
    m_remoteWCLayerTreeHostMap.remove(identifier);
}
#endif

Logger& GPUConnectionToWebProcess::logger()
{
    if (!m_logger) {
        lazyInitialize(m_logger, Logger::create(this));
        m_logger->setEnabled(this, isAlwaysOnLoggingAllowed());
    }

    return *m_logger;
}

void GPUConnectionToWebProcess::didReceiveInvalidMessage(IPC::Connection&, IPC::MessageName messageName, const Vector<uint32_t>&)
{
    RELEASE_LOG_FAULT_WITH_PAYLOAD(IPC, "Received an invalid message %s from WebContent process %" PRIu64 ", requesting for it to be terminated.", description(messageName), m_webProcessIdentifier.toUInt64());
    terminateWebProcess(messageName);
}

void GPUConnectionToWebProcess::lowMemoryHandler(Critical critical, Synchronous synchronous)
{
    if (m_sharedResourceCache)
        m_sharedResourceCache->lowMemoryHandler();
#if ENABLE(VIDEO)
    protect(videoFrameObjectHeap())->lowMemoryHandler();
#endif
}

bool GPUConnectionToWebProcess::addSwiftReceiver(IPC::ReceiverName receiverName, uint64_t identifier, IPC::MessageReceiver& receiver)
{
    if (!identifier)
        m_messageReceiverMap.addMessageReceiver(receiverName, receiver);
    else
        m_messageReceiverMap.addMessageReceiver(receiverName, identifier, receiver);
    return true;
}

void GPUConnectionToWebProcess::removeSwiftReceiver(IPC::ReceiverName receiverName, uint64_t identifier)
{
    if (!identifier)
        m_messageReceiverMap.removeMessageReceiver(receiverName);
    else
        m_messageReceiverMap.removeMessageReceiver(receiverName, identifier);
}

#if ENABLE(WEB_AUDIO) && PLATFORM(IOS_FAMILY)
void GPUConnectionToWebProcess::setAudioDestinationSceneIdentifier(RemoteAudioDestinationIdentifier identifier, String&& sceneIdentifier)
{
    auto target = swiftAudioDestinationSpatialTarget(identifier.toUInt64());
    if (!target.outputUnitIdentifier)
        return;
    auto& currentSceneIdentifier = m_audioDestinationSceneIdentifiers.add(identifier.toUInt64(), String { }).iterator->value;
    if (currentSceneIdentifier == sceneIdentifier)
        return;
    currentSceneIdentifier = WTF::move(sceneIdentifier);
#if HAVE(SPATIAL_AUDIO_EXPERIENCE)
    if (!target.prefersSpatialAudioExperience) {
        RELEASE_LOG(Media, "RemoteAudioDestination::setSceneIdentifier(%" PRIu64 ") %" PUBLIC_LOG_STRING ", but !prefersSpatialAudioExperience, so bailing", identifier.toUInt64(), makeUTF8CString(currentSceneIdentifier));
        return;
    }

    RELEASE_LOG(Media, "RemoteAudioDestination::setSceneIdentifier(%" PRIu64 ") %" PUBLIC_LOG_STRING, identifier.toUInt64(), makeUTF8CString(currentSceneIdentifier));
    RetainPtr experience = WebCore::createSpatialAudioExperienceWithOptions({ .sceneIdentifier = currentSceneIdentifier });
    WebCore::AudioOutputUnit::setSpatialAudioExperience(target.outputUnitIdentifier, experience.get());
#endif
}

void GPUConnectionToWebProcess::audioDestinationWasDeleted(uint64_t identifier)
{
    m_audioDestinationSceneIdentifiers.remove(identifier);
}
#endif

#if PLATFORM(COCOA) && ENABLE(MEDIA_STREAM)
void GPUConnectionToWebProcess::setLastAudioMediaStreamTrackRendererDeviceUsed(const String& deviceID)
{
#if PLATFORM(IOS_FAMILY) && USE(AUDIO_SESSION)
    setAudioSessionPreferredSpeakerID(deviceID != WebCore::AudioMediaStreamTrackRenderer::defaultDeviceID() ? deviceID : emptyString());
#else
    UNUSED_PARAM(deviceID);
#endif
}
#endif

#if ENABLE(VIDEO) && PLATFORM(COCOA)
RemoteAudioVideoRendererProxyManager& GPUConnectionToWebProcess::remoteAudioVideoRendererProxyManager() LIFETIME_BOUND
{
    if (!m_remoteAudioVideoRendererProxyManager)
        lazyInitialize(m_remoteAudioVideoRendererProxyManager, RemoteAudioVideoRendererProxyManager::create(*this));

    return *m_remoteAudioVideoRendererProxyManager;
}
#endif

#if ENABLE(VIDEO)
void GPUConnectionToWebProcess::canDecodeExtendedType(PlatformMediaDecodingType platformType, ContentType contentType, CompletionHandler<void(bool)>&& completionHandler) const
{
    MediaEngineSupportParameters parameters {
        .platformType = platformType,
        .type = contentType,
    };
    MediaPlayerEngineSelection selection {
        .scope = MediaPlayerScope::Supports,
    };
    completionHandler(MediaPlayer::supportsType(parameters, selection) != MediaPlayer::SupportsType::IsNotSupported);
}
#endif

#if PLATFORM(IOS_FAMILY)
void GPUConnectionToWebProcess::providePresentingApplicationPID(WebCore::PageIdentifier pageIdentifier) const
{
#if ENABLE(EXTENSION_CAPABILITIES)
    if (sharedPreferencesForWebProcessValue().mediaCapabilityGrantsEnabled)
        return;
#endif

    ProcessID processID = presentingApplicationPID(pageIdentifier);
    ASSERT(processID);
    protect(MediaSessionHelper::sharedHelper())->providePresentingApplicationPID(processID);
}
#endif

void GPUConnectionToWebProcess::createRenderingBackend(RemoteRenderingBackendIdentifier identifier, IPC::StreamServerConnection::Handle&& connectionHandle)
{
    IPC::StreamServerConnectionParameters params;
#if ENABLE(IPC_TESTING_API)
    params.ignoreInvalidMessageForTesting = connection().ignoreInvalidMessageForTesting();
#endif
    auto streamConnection = IPC::StreamServerConnection::tryCreate(WTF::move(connectionHandle), params);
    MESSAGE_CHECK(streamConnection);

    if (swiftHasRenderingBackend(identifier.toUInt64())) {
        streamConnection->invalidate();
        MESSAGE_CHECK(false);
    }
    Ref renderingBackend = RemoteRenderingBackend::create(*this, identifier, streamConnection.releaseNonNull());
#if PLATFORM(COCOA) && ENABLE(VIDEO)
    swiftAddRenderingBackend(identifier.toUInt64(), renderingBackend, videoFrameObjectHeap(), webProcessIdentity(), !!webProcessIdentity());
#else
    swiftAddRenderingBackend(identifier.toUInt64(), renderingBackend);
#endif
    renderingBackend->startListeningForIPC();
}

Function<void(IPC::MessageName)> GPUConnectionToWebProcess::terminateWebProcessOnInvalidMessage()
{
    return [weakThis = ThreadSafeWeakPtr { *this }, webProcessIdentifier = webProcessIdentifier()](IPC::MessageName messageName) {
        RELEASE_LOG_FAULT_WITH_PAYLOAD(IPC, "Received an invalid message %s from WebContent process %" PRIu64 ", requesting for it to be terminated.", description(messageName), webProcessIdentifier.toUInt64());
        callOnMainRunLoop([weakThis, messageName] {
            if (RefPtr protectedThis = weakThis.get())
                protectedThis->terminateWebProcess(messageName);
        });
    };
}

// The stream connections of the receivers that Swift makes, which can't take their handles, and of CreateGPU's check.
RefPtr<IPC::StreamServerConnection> GPUConnectionToWebProcess::tryCreateStreamConnection(IPC::StreamServerConnection::Handle&& connectionHandle)
{
    IPC::StreamServerConnectionParameters params;
#if ENABLE(IPC_TESTING_API)
    params.ignoreInvalidMessageForTesting = connection().ignoreInvalidMessageForTesting();
#endif
    return IPC::StreamServerConnection::tryCreate(WTF::move(connectionHandle), params);
}

#if ENABLE(WEBGL)
void GPUConnectionToWebProcess::createGraphicsContextGL(RemoteGraphicsContextGLIdentifier identifier, WebCore::GraphicsContextGLAttributes attributes, RemoteRenderingBackendIdentifier renderingBackendIdentifier, IPC::StreamServerConnection::Handle&& connectionHandle)
{
    if (!swiftShouldCreateGraphicsContextGL(identifier.toUInt64(), attributes.supportWebGLDraftExtensions, renderingBackendIdentifier.toUInt64()))
        return;
    RefPtr streamConnection = tryCreateStreamConnection(WTF::move(connectionHandle));
    MESSAGE_CHECK(streamConnection);
    Ref owner = IPC::SwiftReceiverOwner::create(streamConnection.releaseNonNull(), remoteGraphicsContextGLStreamWorkQueueSingleton(), Messages::RemoteGraphicsContextGL::messageReceiverName(), identifier.toUInt64(), sharedPreferencesForWebProcessValue(), terminateWebProcessOnInvalidMessage());
    swiftAddGraphicsContextGL(identifier.toUInt64(), renderingBackendIdentifier.toUInt64(), owner, attributes);
}

#if !PLATFORM(COCOA)
void GPUConnectionToWebProcess::createGraphicsContextGLResources(WebCore::GraphicsContextGLAttributes attributes, uint64_t identifier, RemoteRenderingBackend& renderingBackend, IPC::SwiftReceiverOwner& owner)
{
    // Once it has made the context, the owner keeps it until it stops.
    RemoteGraphicsContextGLResources::create(*this, WTF::move(attributes), RemoteGraphicsContextGLIdentifier { identifier }, renderingBackend, owner);
}
#endif

#endif

#if ENABLE(VIDEO)
void GPUConnectionToWebProcess::performWithMediaPlayerOnMainThread(MediaPlayerIdentifier identifier, Function<void(MediaPlayer&)>&& callback)
{
    callOnMainRunLoopAndWait([&, gpuConnectionToWebProcess = Ref { *this }, identifier] {
        if (auto player = protect(gpuConnectionToWebProcess->remoteMediaPlayerManagerProxy())->mediaPlayer(identifier))
            callback(*player);
    });
}
#endif

#if ENABLE(LINEAR_MEDIA_PLAYER)
VideoReceiverEndpointManager& GPUConnectionToWebProcess::videoReceiverEndpointManager() LIFETIME_BOUND
{
    return m_videoReceiverEndpointManager.get(*this);
}
#endif

#if ENABLE(GPU_PROCESS_WEBGPU_SWIFT)
void GPUConnectionToWebProcess::createGPU(RemoteGPUIdentifier identifier, RemoteRenderingBackendIdentifier renderingBackendIdentifier, IPC::StreamServerConnection::Handle&& connectionHandle)
{
    if (!swiftShouldCreateGPU(identifier.toUInt64(), renderingBackendIdentifier.toUInt64()))
        return;
    RefPtr streamConnection = tryCreateStreamConnection(WTF::move(connectionHandle));
    MESSAGE_CHECK(streamConnection);
    Ref owner = IPC::SwiftReceiverOwner::create(streamConnection.releaseNonNull(), "WebGPU work queue"_s, Messages::RemoteGPU::messageReceiverName(), identifier.toUInt64(), sharedPreferencesForWebProcessValue(), terminateWebProcessOnInvalidMessage());
#if HAVE(TASK_IDENTITY_TOKEN)
    MachSendRight webProcessResourceOwner { webProcessIdentity().taskId() };
#else
    MachSendRight webProcessResourceOwner;
#endif
#if PLATFORM(COCOA) && ENABLE(VIDEO)
    swiftAddGPU(identifier.toUInt64(), renderingBackendIdentifier.toUInt64(), owner, WTF::move(webProcessResourceOwner), videoFrameObjectHeap(), webProcessIdentity(), !!webProcessIdentity());
#else
    swiftAddGPU(identifier.toUInt64(), renderingBackendIdentifier.toUInt64(), owner, WTF::move(webProcessResourceOwner));
#endif
}

#else
void GPUConnectionToWebProcess::createGPU(RemoteGPUIdentifier, RemoteRenderingBackendIdentifier renderingBackendIdentifier, IPC::StreamServerConnection::Handle&& connectionHandle)
{
    if (!swiftHasRenderingBackend(renderingBackendIdentifier.toUInt64()))
        return;
    RefPtr streamConnection = tryCreateStreamConnection(WTF::move(connectionHandle));
    MESSAGE_CHECK(streamConnection);
    // Nothing keeps the connection, which must be invalidated before it is destroyed.
    streamConnection->invalidate();
}
#endif

void GPUConnectionToWebProcess::setNowPlayingInfoForPage(NowPlayingInfo&& nowPlayingInfo, std::optional<WebCore::PageIdentifier> pageIdentifier)
{
    if (pageIdentifier)
        swiftSetNowPlayingInfo(WTF::move(nowPlayingInfo), pageIdentifier->toUInt64());
}

void GPUConnectionToWebProcess::reuseNowPlayingArtworkImage(NowPlayingInfo& nowPlayingInfo, const NowPlayingInfo& previousInfo)
{
    auto& previousArtwork = previousInfo.metadata.artwork;
    if (nowPlayingInfo.metadata.artwork && !nowPlayingInfo.metadata.artwork->image && previousArtwork && previousArtwork->src == nowPlayingInfo.metadata.artwork->src)
        nowPlayingInfo.metadata.artwork->image = previousArtwork->image;
}

void GPUConnectionToWebProcess::setIsNowPlayingManagerClient(bool isClient)
{
    if (isClient)
        gpuProcess().nowPlayingManager().addClient(*this);
    else
        gpuProcess().nowPlayingManager().removeClient(*this);
}

void GPUConnectionToWebProcess::setNowPlayingManagerInfo(const NowPlayingInfo& info)
{
    gpuProcess().nowPlayingManager().setNowPlayingInfo(info);
}

void GPUConnectionToWebProcess::postNowPlayingRemoteControlCommandForTesting(WebCore::PlatformMediaSessionRemoteControlCommandType type, const WebCore::PlatformMediaSessionRemoteCommandArgument& argument)
{
    gpuProcess().nowPlayingManager().didReceiveRemoteControlCommand(type, argument);
}

#if PLATFORM(COCOA) && ENABLE(VIDEO)
void GPUConnectionToWebProcess::hostedVideoLayerBoundsForTesting(WebCore::MediaPlayerClientIdentifier mediaElementIdentifier, CompletionHandler<void(std::optional<WebCore::FloatRect>)>&& completionHandler)
{
    if (auto bounds = protect(remoteMediaPlayerManagerProxy())->hostedVideoLayerBoundsForTesting(mediaElementIdentifier)) {
        completionHandler(WTF::move(bounds));
        return;
    }

    if (RefPtr rendererManager = m_remoteAudioVideoRendererProxyManager) {
        completionHandler(rendererManager->hostedVideoLayerBoundsForTesting(mediaElementIdentifier));
        return;
    }

    completionHandler(std::nullopt);
}
#endif

void GPUConnectionToWebProcess::setNowPlayingManagerRemoteCommands(uint32_t commandMask, bool supportsSeeking)
{
    static_assert(std::to_underlying(PlatformMediaSession::RemoteControlCommandType::EndScrubbingCommand) < 32);
    RemoteCommandListener::RemoteCommandsSet commands;
    for (uint8_t type = 0; type < 32; ++type) {
        if (commandMask & (1u << type) && isValidEnum<PlatformMediaSession::RemoteControlCommandType>(type))
            commands.add(static_cast<PlatformMediaSession::RemoteControlCommandType>(type));
    }
    Ref gpuProcess = this->gpuProcess();
    gpuProcess->nowPlayingManager().setSupportsSeeking(supportsSeeking);
    gpuProcess->nowPlayingManager().setSupportedRemoteCommands(commands);
}

void GPUConnectionToWebProcess::didReceiveRemoteControlCommand(PlatformMediaSession::RemoteControlCommandType type, const PlatformMediaSession::RemoteCommandArgument& argument)
{
    auto session = swiftRemoteCommandTargetSession();
    m_connection->send(Messages::GPUProcessConnection::DidReceiveRemoteCommand(type, argument, MediaSessionIdentifier::isValidIdentifier(session) ? std::optional { MediaSessionIdentifier { session } } : std::nullopt), 0);
}


#if PLATFORM(IOS_FAMILY)
void GPUConnectionToWebProcess::ensureMediaSessionHelper()
{
    if (!m_mediaSessionHelperProxy)
        lazyInitialize(m_mediaSessionHelperProxy, RemoteMediaSessionHelperProxy::create(*this));
}

void GPUConnectionToWebProcess::setMonitorsWirelessRoutes(bool monitors)
{
    Ref helper = MediaSessionHelper::sharedHelper();
    if (monitors)
        helper->startMonitoringWirelessRoutes();
    else
        helper->stopMonitoringWirelessRoutes();
}
#endif

void GPUConnectionToWebProcess::setMediaOverridesForTesting(MediaOverridesForTesting overrides)
{
    if (!m_sharedPreferencesForWebProcess.allowTestOnlyIPC) {
        MESSAGE_CHECK(!overrides.systemHasAC && !overrides.systemHasBattery && !overrides.vp9HardwareDecoderDisabled && !overrides.vp9DecoderDisabled && !overrides.vp9ScreenSizeAndScale);
#if PLATFORM(COCOA)
#if ENABLE(VP9)
        VP9TestingOverrides::singleton().resetOverridesToDefaultValues();
#endif
        SystemBatteryStatusTestingOverrides::singleton().resetOverridesToDefaultValues();
#endif
        return;
    }
#if ENABLE(VP9) && PLATFORM(COCOA)
    VP9TestingOverrides::singleton().setHardwareDecoderDisabled(WTF::move(overrides.vp9HardwareDecoderDisabled));
    VP9TestingOverrides::singleton().setVP9DecoderDisabled(WTF::move(overrides.vp9DecoderDisabled));
    VP9TestingOverrides::singleton().setVP9ScreenSizeAndScale(WTF::move(overrides.vp9ScreenSizeAndScale));
#endif

#if PLATFORM(COCOA)
    SystemBatteryStatusTestingOverrides::singleton().setHasAC(WTF::move(overrides.systemHasAC));
    SystemBatteryStatusTestingOverrides::singleton().setHasBattery(WTF::move(overrides.systemHasBattery));
#endif
}

bool GPUConnectionToWebProcess::dispatchSyncMessage(IPC::Connection& connection, IPC::Decoder& decoder, UniqueRef<IPC::Encoder>& replyEncoder)
{
    switch (decoder.messageReceiverName()) {
#if ENABLE(VIDEO)
    case IPC::ReceiverName::RemoteMediaPlayerManagerProxy:
        protect(remoteMediaPlayerManagerProxy())->didReceiveSyncMessageFromWebProcess(connection, decoder, replyEncoder);
        return true;
    case IPC::ReceiverName::RemoteMediaPlayerProxy:
        protect(remoteMediaPlayerManagerProxy())->didReceiveSyncPlayerMessage(connection, decoder, replyEncoder);
        return true;
#endif
#if ENABLE(VIDEO) && PLATFORM(COCOA)
    case IPC::ReceiverName::RemoteAudioVideoRendererProxyManager:
        protect(remoteAudioVideoRendererProxyManager())->didReceiveSyncMessage(connection, decoder, replyEncoder);
        return true;
#endif
#if ENABLE(IPC_TESTING_API)
    case IPC::ReceiverName::IPCTester:
        m_ipcTester->didReceiveSyncMessage(connection, decoder, replyEncoder);
        return true;
#endif
    default:
        break;
    }
    if (m_messageReceiverMap.dispatchSyncMessage(connection, decoder, replyEncoder))
        return true;
    return swiftRoutesUnregisteredReceiver(decoder.messageReceiverName());
}

#if ENABLE(MEDIA_STREAM)
void GPUConnectionToWebProcess::prewarmEchoCancellingAudioCapture()
{
#if PLATFORM(MAC) && ENABLE(MEDIA_STREAM)
    CoreAudioCaptureUnit::defaultSingleton().prewarmAudioUnitCreation();
#endif
}


bool GPUConnectionToWebProcess::setCaptureAttributionString()
{
#if PLATFORM(COCOA)
    return gpuProcess().setCaptureAttributionString(m_captureOrigin->data());
#else
    return false;
#endif
}
#endif // ENABLE(MEDIA_STREAM)

#if ENABLE(VIDEO)
RemoteVideoFrameObjectHeap& GPUConnectionToWebProcess::videoFrameObjectHeap() const
{
    return *m_videoFrameObjectHeap.get();
}
#endif


#if PLATFORM(COCOA) && ENABLE(MEDIA_STREAM)
void GPUConnectionToWebProcess::updateSampleBufferDisplayLayerBoundsAndPosition(SampleBufferDisplayLayerIdentifier identifier, WebCore::FloatRect bounds, std::optional<MachSendRightAnnotated>&& fence)
{
    swiftUpdateSampleBufferDisplayLayerBoundsAndPosition(identifier.toUInt64(), bounds, WTF::move(fence));
}
#endif

#if HAVE(AUDIT_TOKEN)
std::optional<audit_token_t> GPUConnectionToWebProcess::presentingApplicationAuditToken(WebCore::PageIdentifier pageIdentifier) const
{
    auto iterator = m_presentingApplicationAuditTokens.find(pageIdentifier);
    if (iterator != m_presentingApplicationAuditTokens.end())
        return iterator->value.auditToken();

    if (auto parentAuditToken = protect(m_gpuProcess->parentProcessConnection())->getAuditToken())
        return *parentAuditToken;

    return std::nullopt;
}

void GPUConnectionToWebProcess::setPresentingApplicationAuditToken(WebCore::PageIdentifier pageIdentifier, std::optional<CoreIPCAuditToken> auditToken)
{
    if (auditToken)
        m_presentingApplicationAuditTokens.set(pageIdentifier, *auditToken);
    else
        m_presentingApplicationAuditTokens.remove(pageIdentifier);
}
#endif

#if ENABLE(IPC_TESTING_API)
void GPUConnectionToWebProcess::takeInvalidMessageStringForTesting(CompletionHandler<void(String&&)>&& callback)
{
    String error = connection().takeErrorString();
    if (error.isNull())
        error = emptyString();
    callback(WTF::move(error));
}
#endif

} // namespace WebKit

#undef MESSAGE_CHECK

#endif // ENABLE(GPU_PROCESS)
