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

#pragma once

#if ENABLE(GPU_PROCESS) && ENABLE(VIDEO) && PLATFORM(COCOA)

#include "Connection.h"
#include "LayerHostingContextManager.h"
#include "MessageReceiver.h"
#include "RemoteAudioVideoRendererIdentifier.h"
#include "RemoteAudioVideoRendererState.h"
#include "RemoteCDMInstanceIdentifier.h"
#include "RemoteLegacyCDMSessionIdentifier.h"
#include "RemoteVideoFrameProxy.h"
#include "SwiftCoding.h"
#include <WebCore/AudioVideoRendererAVFObjC.h>
#include <WebCore/HTMLMediaElementIdentifier.h>
#include <WebCore/MediaPlayerIdentifier.h>
#include <WebCore/MediaSampleConverter.h>
#include <WebCore/MediaSamplesBlock.h>
#include <WebCore/ShareableBitmapHandle.h>
#include <WebCore/SharedTimebase.h>
#include <wtf/Logger.h>
#include <wtf/MachSendRightAnnotated.h>
#include <wtf/Markable.h>
#include <wtf/MediaTime.h>
#include <wtf/NativePromiseSettler.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/ThreadSafeWeakPtr.h>

namespace WebKit {

class GPUConnectionToWebProcess;
class RemoteVideoFrameObjectHeap;
struct SharedPreferencesForWebProcess;

// Receives the audio and video renderer messages of one web process's connection to the GPU process. The renderers are
// AudioVideoRendererAVFObjC, whose Swift cores do the work: its Swift state (RemoteAudioVideoRendererProxyManager.swift),
// which m_swiftState holds, keeps the renderers with their layer hosting and sample converters, is each core's client,
// and handles every message. What Swift can't hold or reach of the renderers, their timebases, frames, layers and
// content keys is done here, for it.
// Destroyed on the main thread like the GPUConnectionToWebProcess that owns it, since it holds media objects that
// expect to be torn down there.
class SWIFT_PRIVATE_FILEID("WebKit/RemoteAudioVideoRendererProxyManager.swift") RemoteAudioVideoRendererProxyManager final : public IPC::MessageReceiver, public ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr<RemoteAudioVideoRendererProxyManager, WTF::DestructionThread::Main> {
    WTF_MAKE_TZONE_ALLOCATED(RemoteAudioVideoRendererProxyManager);
public:
    static Ref<RemoteAudioVideoRendererProxyManager> create(GPUConnectionToWebProcess&);
    ~RemoteAudioVideoRendererProxyManager();

    void ref() const final { ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr::ref(); }
    void deref() const final { ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr::deref(); }

    void connectionToWebProcessClosed();

    // IPC::MessageReceiver
    void didReceiveMessage(IPC::Connection&, IPC::Decoder&) final;
    void didReceiveSyncMessage(IPC::Connection&, IPC::Decoder&, UniqueRef<IPC::Encoder>&) final;

    // Implemented in Swift: the connection's shared preferences, which the Swift state holds the connection for.
    SWIFT_MAIN_ACTOR std::optional<SharedPreferencesForWebProcess> sharedPreferencesForWebProcess() const;

#if ENABLE(LINEAR_MEDIA_PLAYER)
    RefPtr<WebCore::AudioVideoRenderer> rendererFor(std::optional<WebCore::MediaPlayerIdentifier>) const;
#endif

    std::optional<WebCore::FloatRect> hostedVideoLayerBoundsForTesting(WebCore::HTMLMediaElementIdentifier) const;

    // What the Swift state waits for, and calls back with.
    using BitmapImagePromiseSettler = WTF::NativePromiseSettler<WebCore::AudioVideoRenderer::BitmapImagePromise>;
    using BitmapImageResult = BitmapImagePromiseSettler::Result;
    using HostingContextPromiseSettler = WTF::NativePromiseSettler<LayerHostingContextManager::HostingContextPromise>;
    using HostingContextResult = HostingContextPromiseSettler::Result;
    using MediaPromiseSettler = WTF::NativePromiseSettler<WebCore::MediaPromise>;

private:
    explicit RemoteAudioVideoRendererProxyManager(GPUConnectionToWebProcess&);

    // For the Swift state, which keeps the renderers. CreateManager's renderer and its timebase, whose handle, or nullopt
    // without a timebase, it encodes as the reply: Swift can't hold the handle.
    WebCore::AudioVideoRendererAVFObjC* createRenderer(IPC::SwiftReplyEncoder&) SWIFT_RETURNS_RETAINED;
    void registerNotifications(WebCore::AudioVideoRendererAVFObjC&, uint64_t identifier);
#if ENABLE(LINEAR_MEDIA_PLAYER)
    void setVideoTarget(WebCore::AudioVideoRendererAVFObjC&, WebCore::HTMLMediaElementIdentifier, WebCore::MediaPlayerIdentifier);
#endif
    // The renderer's layer hosting, which the C++ renderer context keeps.
    void sendLayerHostingContextIfNeeded(uint64_t identifier, bool paused, WebCore::AudioVideoRendererAVFObjC&, bool canShowWhileLocked);
    void setVideoLayerSizeFenced(uint64_t identifier, WebCore::AudioVideoRendererAVFObjC&, const WebCore::FloatSize&, IPC::CxxDecodedArgument<WTF::MachSendRightAnnotated>&);
    void setLayerSize(uint64_t identifier, const WebCore::FloatSize& size) { contextFor(identifier).layerHostingContextManager.setVideoLayerSize(size); }
    void setLayerSizeIfPossible(uint64_t identifier) { contextFor(identifier).layerHostingContextManager.setVideoLayerSizeIfPossible(); }
    Ref<LayerHostingContextManager::HostingContextPromise> hostingContextRequest(uint64_t identifier) { return contextFor(identifier).layerHostingContextManager.requestHostingContext(); }
    static bool hasTrackInfo(const WebCore::MediaSampleConverter&);
    static bool enqueueSample(WebCore::AudioVideoRendererAVFObjC&, WebCore::MediaSampleConverter&, uint64_t trackIdentifier, IPC::CxxDecodedArgument<WebCore::MediaSamplesBlock>&, IPC::CxxDecodedArgument<std::optional<MediaTime>>&);
    std::optional<RemoteVideoFrameProxy::Properties> takeCurrentVideoFrame(WebCore::AudioVideoRendererAVFObjC&, IPC::CxxDecodedArgument<RemoteVideoFrameReference>&) const;
    static void encodeCurrentBitmapImageReply(IPC::SwiftReplyEncoder&, const BitmapImageResult&);
#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
    void setLegacyCDMSession(WebCore::AudioVideoRendererAVFObjC&, IPC::CxxDecodedArgument<std::optional<RemoteLegacyCDMSessionIdentifier>>&);
#endif
#if ENABLE(ENCRYPTED_MEDIA)
    void setCDMInstance(WebCore::AudioVideoRendererAVFObjC&, IPC::CxxDecodedArgument<std::optional<RemoteCDMInstanceIdentifier>>&);
#endif
    // The manager's ALWAYS_LOG lines, with the values the C++ handlers logged.
    void logAlways(const String& function, const String& identifier) const;
    void logAlways(const String& function, uint64_t identifier) const;
    void logAlways(const String& function, const String& identifier, const WebCore::FloatSize&) const;
    void logAlwaysWithSizeLabel(const String& function, const String& identifier, const WebCore::FloatSize&) const;
    template<typename... Arguments> void logAlwaysFor(const String& function, const Arguments&...) const;

    // Implemented in Swift: what the renderer's notifications do, if the identifier is still a renderer's.
    SWIFT_MAIN_ACTOR void firstFrameAvailable(uint64_t identifier);
    SWIFT_MAIN_ACTOR void rendereringModeChanged(uint64_t identifier);

    // The Swift state's renderers, with what the C++ looks them up by and their layer hosting, in the order the C++
    // walked them: Swift adds and removes each as it adds it to its table and removes it.
    void addRenderer(uint64_t identifier, WebCore::AudioVideoRendererAVFObjC&, WebCore::HTMLMediaElementIdentifier, WebCore::MediaPlayerIdentifier);
    void removeRenderer(uint64_t identifier) { m_renderers.remove(RemoteAudioVideoRendererIdentifier(identifier)); }
    struct RendererContext {
        RefPtr<WebCore::AudioVideoRenderer> renderer;
        Markable<WebCore::HTMLMediaElementIdentifier> mediaElementIdentifier;
#if ENABLE(LINEAR_MEDIA_PLAYER)
        Markable<WebCore::MediaPlayerIdentifier> playerIdentifier;
#endif
        LayerHostingContextManager layerHostingContextManager;
    };
    RendererContext& contextFor(uint64_t identifier) LIFETIME_BOUND;

    // Implemented in Swift: the Swift state rejects what each renderer has pending.
    void clear();

    // Implemented in Swift: the state sends the renderers' notifications on the connection, and reads the shared
    // preferences of the GPU connection, which setGPUConnection() gives it and it holds until clear().
    uintptr_t createSwiftState(IPC::Connection&);
    SWIFT_MAIN_ACTOR void setGPUConnection(GPUConnectionToWebProcess&);
    // Unsafe: the state must be the one createSwiftState() made, which only the destructor releases.
    SWIFT_UNSAFE static void destroySwiftState(uintptr_t);
    // m_swiftState, for Swift, which can only read it.
    uintptr_t swiftState() const { return m_swiftState; }

#if !RELEASE_LOG_DISABLED
    Logger& logger() LIFETIME_BOUND { return m_logger; }
    NODELETE WTFLogChannel& logChannel() const;
    ASCIILiteral logClassName() const { return "RemoteAudioVideoRendererProxyManager"; }
    uint64_t logIdentifier() const { return m_logIdentifier; }
#endif

    const Ref<RemoteVideoFrameObjectHeap> m_videoFrameObjectHeap;

    ThreadSafeWeakRef<GPUConnectionToWebProcess> m_gpuConnectionToWebProcess;
    HashMap<RemoteAudioVideoRendererIdentifier, RendererContext> m_renderers;
#if !RELEASE_LOG_DISABLED
    uint64_t m_logIdentifier { 0 };
    const Ref<Logger> m_logger;
#endif
    // A retained reference to the Swift state, as an address, from the constructor to the destructor.
    uintptr_t m_swiftState __attribute__((availability(swift, unavailable))) { 0 };
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

}

#endif
