/*
 * Copyright (C) 2011-2026 Apple Inc. All rights reserved.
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
#import "MediaPlayerPrivateAVFoundationObjC.h"

#if ENABLE(VIDEO) && USE(AVFOUNDATION)

#import "AVAssetMIMETypeCache.h"
#import "AVAssetTrackUtilities.h"
#import "AVTrackPrivateAVFObjCImpl.h"
#import "AudioMediaStreamTrackRenderer.h"
#import "AudioSourceProviderAVFObjC.h"
#import "AudioTrackPrivateAVFObjC.h"
#import "AuthenticationChallenge.h"
#import "CDMInstanceFairPlayStreamingAVFObjC.h"
#import "CDMSessionAVFoundationObjC.h"
#import "CVUtilities.h"
#import "ColorSpaceCG.h"
#import "ContentTypeUtilities.h"
#import "Cookie.h"
#import "FloatConversion.h"
#import "FourCC.h"
#import "GraphicsContext.h"
#import "IOSurface.h"
#import "ImageRotationSessionVT.h"
#import "InbandChapterTrackPrivateAVFObjC.h"
#import "InbandMetadataTextTrackPrivateAVF.h"
#import "InbandTextTrackPrivateAVFObjC.h"
#import "Logging.h"
#import "MediaPlaybackTargetCocoa.h"
#import "MediaPlaybackTargetMock.h"
#import "MediaPlayerAVFoundationHost.h"
#import "MediaSelectionGroupAVFObjC.h"
#import "MediaSessionManagerCocoa.h"
#import "MessageClientForTesting.h"
#import "MessageForTesting.h"
#import "OutOfBandTextTrackPrivateAVF.h"
#import "PixelBufferConformerCV.h"
#import "PlatformDynamicRangeLimitCocoa.h"
#import "PlatformMediaResourceLoader.h"
#import "PlatformScreen.h"
#import "PlatformTextTrack.h"
#import "PlatformTimeRanges.h"
#import "QueuedVideoOutput.h"
#import "ScriptDisallowedScope.h"
#import "SecurityOrigin.h"
#import "SerializedPlatformDataCueCocoa.h"
#import "SpatialAudioExperienceHelper.h"
#import "TextTrack.h"
#import "TextTrackRepresentation.h"
#import "UTIUtilities.h"
#import "VideoFrameCV.h"
#import "VideoLayerManagerObjC.h"
#import "VideoTrackPrivateAVFObjC.h"
#import "WebCoreAVFResourceLoader.h"
#import "WebCoreCALayerExtras.h"
#import "WebCoreNSURLSession.h"
#import "WebCore-Swift.h"
#import <AVFoundation/AVAssetTrack.h>
#import <AVFoundation/AVMediaSelectionGroup.h>
#import <AVFoundation/AVMetadataItem.h>
#import <AVFoundation/AVPlayer.h>
#import <AVFoundation/AVPlayerItem.h>
#import <AVFoundation/AVPlayerItemOutput.h>
#import <AVFoundation/AVPlayerItemTrack.h>
#import <AVFoundation/AVPlayerLayer.h>
#import <AVFoundation/AVTime.h>
#import <CoreVideo/CoreVideo.h>
#import <JavaScriptCore/DataView.h>
#import <JavaScriptCore/JSCInlines.h>
#import <JavaScriptCore/TypedArrayInlines.h>
#import <JavaScriptCore/Uint16Array.h>
#import <JavaScriptCore/Uint32Array.h>
#import <JavaScriptCore/Uint8Array.h>
#import <VideoToolbox/VideoToolbox.h>
#import <functional>
#import <objc/runtime.h>
#import <pal/avfoundation/MediaTimeAVFoundation.h>
#import <pal/avfoundation/OutputContext.h>
#import <pal/spi/cocoa/AVFoundationSPI.h>
#import <pal/spi/cocoa/QuartzCoreSPI.h>
#import <wtf/BlockObjCExceptions.h>
#import <wtf/BlockPtr.h>
#import <wtf/CompletionHandler.h>
#import <wtf/Function.h>
#import <wtf/ListHashSet.h>
#import <wtf/NativePromise.h>
#import <wtf/NeverDestroyed.h>
#import <wtf/RuntimeApplicationChecks.h>
#import <wtf/darwin/DispatchOSObject.h>
#import <wtf/TZoneMallocInlines.h>
#import <wtf/URL.h>
#import <wtf/WorkQueue.h>
#import <wtf/cocoa/VectorCocoa.h>
#import <wtf/darwin/DispatchExtras.h>
#import <wtf/text/CString.h>
#import <wtf/threads/BinarySemaphore.h>

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
#import "MediaPlaybackTarget.h"
#endif

#if PLATFORM(IOS_FAMILY)
#import "LocalizedDeviceModel.h"
#import "WAKAppKitStubs.h"
#import <CoreImage/CoreImage.h>
#import <UIKit/UIDevice.h>
#import <mach/mach_port.h>
#import <pal/ios/UIKitSoftLink.h>
#else
#import <Foundation/NSGeometry.h>
#import <QuartzCore/CoreImage.h>
#endif

#import "CoreVideoSoftLink.h"
#import "MediaRemoteSoftLink.h"

#import <pal/cocoa/MediaToolboxSoftLink.h>

#if PLATFORM(MAC)
#if USE(APPLE_INTERNAL_SDK) && __has_include(<WebKitAdditions/AVPlayerAdditions.mm>)
#import <WebKitAdditions/AVPlayerAdditions.mm>
#else
NODELETE static void setPlayerScreenReserved(AVPlayer *, bool) { }
#endif
#endif

// Note: This must be defined before our SOFT_LINK macros:
@class AVMediaSelectionOption;
@interface AVMediaSelectionOption (OutOfBandExtensions)
@property (nonatomic, readonly) NSString* outOfBandSource;
@property (nonatomic, readonly) NSString* outOfBandIdentifier;
@end

@interface AVURLAsset (WebKitExtensions)
@property (nonatomic, readonly) NSURL *resolvedURL;
@end

@interface AVPlayer (Staging_100128644)
@property (assign, nonatomic) BOOL preventsAutomaticBackgroundingDuringVideoPlayback;
@end

#import <pal/cf/CoreMediaSoftLink.h>
#import <pal/cocoa/AVFoundationSoftLink.h>

SOFT_LINK_FRAMEWORK(MediaToolbox)
SOFT_LINK_OPTIONAL(MediaToolbox, MTEnableCaption2015Behavior, Boolean, (), ())

#if PLATFORM(IOS_FAMILY)

#if HAVE(MEDIAEXPERIENCE_AVSYSTEMCONTROLLER)
SOFT_LINK_PRIVATE_FRAMEWORK(MediaExperience)
SOFT_LINK_CONSTANT(MediaExperience, AVController_RouteDescriptionKey_RouteCurrentlyPicked, NSString *)
SOFT_LINK_CONSTANT(MediaExperience, AVController_RouteDescriptionKey_RouteName, NSString *)
SOFT_LINK_CONSTANT(MediaExperience, AVController_RouteDescriptionKey_AVAudioRouteName, NSString *)
#define AVController_RouteDescriptionKey_RouteCurrentlyPicked getAVController_RouteDescriptionKey_RouteCurrentlyPickedSingleton()
#define AVController_RouteDescriptionKey_RouteName getAVController_RouteDescriptionKey_RouteNameSingleton()
#define AVController_RouteDescriptionKey_AVAudioRouteName getAVController_RouteDescriptionKey_AVAudioRouteNameSingleton()
#endif // HAVE(MEDIAEXPERIENCE_AVSYSTEMCONTROLLER)

#endif // PLATFORM(IOS_FAMILY)

using namespace WebCore;

@interface WebCoreAVFMovieObserver : NSObject <AVPlayerItemLegibleOutputPushDelegate, AVPlayerItemMetadataOutputPushDelegate, AVPlayerItemMetadataCollectorPushDelegate>
{
    ThreadSafeWeakPtr<MediaPlayerPrivateAVFoundationObjC> m_player;
}
-(id)initWithPlayer:(ThreadSafeWeakPtr<MediaPlayerPrivateAVFoundationObjC>&&)callback;
-(void)disconnect;
- (void)legibleOutput:(id)output didOutputAttributedStrings:(NSArray *)strings nativeSampleBuffers:(NSArray *)nativeSamples forItemTime:(CMTime)itemTime;
- (void)outputSequenceWasFlushed:(id)output;
- (void)metadataCollector:(AVPlayerItemMetadataCollector *)metadataCollector didCollectDateRangeMetadataGroups:(NSArray<AVDateRangeMetadataGroup *> *)metadataGroups indexesOfNewGroups:(NSIndexSet *)indexesOfNewGroups indexesOfModifiedGroups:(NSIndexSet *)indexesOfModifiedGroups;
- (void)metadataOutput:(AVPlayerItemMetadataOutput *)output didOutputTimedMetadataGroups:(NSArray<AVTimedMetadataGroup *> *)groups fromPlayerItemTrack:(AVPlayerItemTrack *)track;
@end

namespace WebCore {

class MediaPlayerPrivateAVFoundationObjC::Factory final : public MediaPlayerFactory {
    WTF_MAKE_TZONE_ALLOCATED_INLINE(Factory);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(Factory);
private:
    MediaPlayerEnums::MediaEngineIdentifier identifier() const final { return MediaPlayerEnums::MediaEngineIdentifier::AVFoundation; };

    Ref<MediaPlayerPrivateInterface> createMediaEnginePlayer(MediaPlayer& player) const final
    {
        return adoptRef(*new MediaPlayerPrivateAVFoundationObjC(player));
    }

    void getSupportedTypes(HashSet<String>& types) const final
    {
        types = MediaPlayerPrivateAVFoundationObjC::supportedTypes();
    }

    MediaPlayer::SupportsType supportsTypeAndCodecs(const MediaEngineSupportParameters& parameters) const final
    {
        return MediaPlayerPrivateAVFoundationObjC::supportsTypeAndCodecs(parameters);
    }

    HashSet<SecurityOriginData> originsInMediaCache(const String& path) const final
    {
        return MediaPlayerPrivateAVFoundationObjC::originsInMediaCache(path);
    }

    void clearMediaCache(const String& path, WallTime modifiedSince) const final
    {
        return MediaPlayerPrivateAVFoundationObjC::clearMediaCache(path, modifiedSince);
    }

    void clearMediaCacheForOrigins(const String& path, const HashSet<SecurityOriginData>& origins) const final
    {
        return MediaPlayerPrivateAVFoundationObjC::clearMediaCacheForOrigins(path, origins);
    }

    bool supportsKeySystem(const String& keySystem, const String& mimeType) const final
    {
        return MediaPlayerPrivateAVFoundationObjC::supportsKeySystem(keySystem, mimeType);
    }
};

void MediaPlayerPrivateAVFoundationObjC::registerMediaEngine(MediaEngineRegistrar registrar)
{
    if (RemoteMediaPlayerSupport::registerRemoteEngineIfAvailable(registrar, MediaPlayerEnums::MediaEngineIdentifier::AVFoundation, PlatformMediaDecodingType::FileOrHLS))
        return;
    if (!isAvailable())
        return;

    ASSERT(AVAssetMIMETypeCache::singleton().isAvailable());

    registrar(makeUnique<Factory>());
}

struct MediaPlayerPrivateAVFoundationObjC::Core {
    typedef MediaPlayerPrivateAVFoundationObjC::Core MediaPlayerAVFoundationCoreHolder;
    WTF_MAKE_TZONE_ALLOCATED_INLINE(MediaPlayerAVFoundationCoreHolder);
public:
    MediaPlayerAVFoundationCore swift;
};

// MediaPlayerAVFoundationCore.swift's and MediaPlayerPrivateAVFoundation.swift's status values.
static_assert(AVPlayerItemStatusUnknown == 0 && AVPlayerItemStatusFailed == 2);
static_assert(AVPlayerTimeControlStatusPaused == 0 && AVPlayerTimeControlStatusWaitingToPlayAtSpecifiedRate == 1 && AVPlayerTimeControlStatusPlaying == 2);

MediaPlayerPrivateAVFoundationObjC::MediaPlayerPrivateAVFoundationObjC(MediaPlayer& player)
    : MediaPlayerPrivateAVFoundation(player)
    , m_videoLayerManager(makeUniqueRef<VideoLayerManagerObjC>(protect(logger()), logIdentifier()))
    , m_objcObserver(adoptNS([[WebCoreAVFMovieObserver alloc] initWithPlayer:*this]))
    , m_mediaResourceLoader { player.mediaResourceLoader() }
    , m_targetDispatcher { m_mediaResourceLoader->targetDispatcher() }
{
    ALWAYS_LOG(LOGIDENTIFIER);
    m_core = makeUnique<Core>(MediaPlayerAVFoundationCore::init(MediaPlayerAVFoundationHost::create(*this).ptr()));
    m_coreKey = m_core->swift.registeredKey();
    m_muted = player.muted();
    m_volume = player.volume();
    m_isVideoPlayer = player.isVideoPlayer();
    m_suppressesAudioRendering = m_isVideoPlayer;

#if HAVE(SPATIAL_TRACKING_LABEL)
    m_defaultSpatialTrackingLabel = player.defaultSpatialTrackingLabel();
    m_spatialTrackingLabel = player.spatialTrackingLabel();
#endif
#if ENABLE(LINEAR_MEDIA_PLAYER)
    setVideoTarget(player.videoTarget());
#endif
}

MediaPlayerPrivateAVFoundationObjC::~MediaPlayerPrivateAVFoundationObjC()
{
    [[m_avAsset resourceLoader] setDelegate:nil queue:0];

    forEachResourceLoader([&] (auto& loader) {
        m_targetDispatcher->dispatch([loader = Ref { loader }] () mutable {
            loader->stopLoading();
        });
    });

    if (RefPtr videoOutput = m_videoOutput)
        videoOutput->invalidate();

    if (m_videoLayer)
        destroyVideoLayer();

    cancelLoad();
    m_core->swift.unregister();
}

void MediaPlayerPrivateAVFoundationObjC::disconnectObserver()
{
    [m_objcObserver disconnect];
}

void MediaPlayerPrivateAVFoundationObjC::createAVPlayerItemFromAsset()
{
    m_avPlayerItem = adoptNS([PAL::allocAVPlayerItemInstance() initWithAsset:m_avAsset]);
}

#if ENABLE(WIRELESS_PLAYBACK_TARGET) && !PLATFORM(IOS_FAMILY)
void MediaPlayerPrivateAVFoundationObjC::restorePlaybackTarget()
{
    if (m_shouldPlayToPlaybackTarget) {
        // Clear m_shouldPlayToPlaybackTarget so doesn't return without doing anything.
        m_shouldPlayToPlaybackTarget = false;
        setShouldPlayToPlaybackTarget(true);
    }
}
#endif

void MediaPlayerPrivateAVFoundationObjC::resumeVideoFrameMetadataGathering()
{
    if (m_isGatheringVideoFrameMetadata)
        startVideoFrameMetadataGathering();
}

#if PLATFORM(MAC)
void MediaPlayerPrivateAVFoundationObjC::setAVPlayerScreenReserved(bool reserved)
{
    setPlayerScreenReserved(m_avPlayer.get(), reserved);
}
#endif

void MediaPlayerPrivateAVFoundationObjC::createVideoLayer()
{
    if (!m_avPlayer || m_haveBeenAskedToCreateLayer)
        return;

    ensureOnMainThread([weakThis = ThreadSafeWeakPtr { *this }] {
        if (RefPtr protectedThis = weakThis)
            protectedThis->createVideoLayerOnMainThread();
    });
}

void MediaPlayerPrivateAVFoundationObjC::notifyNewVideoFrameMetadata()
{
    if (auto player = this->player())
        player->onNewVideoFrameMetadata(WTF::move(*m_videoFrameMetadata), m_lastPixelBuffer.get());
}

// FIXME: Move these two to Swift when Swift no longer retains the manager and the layer around each call (no radar: not yet filed).
bool MediaPlayerPrivateAVFoundationObjC::hasVideoInlineLayer() const
{
    return !!m_videoLayerManager->videoInlineLayer();
}

bool MediaPlayerPrivateAVFoundationObjC::hasContextRenderer() const
{
    return !!m_videoOutput;
}

bool MediaPlayerPrivateAVFoundationObjC::captionManualSelectionMode()
{
    static bool manualSelectionMode = MTEnableCaption2015BehaviorPtr() && MTEnableCaption2015BehaviorPtr()();
    return manualSelectionMode;
}

size_t MediaPlayerPrivateAVFoundationObjC::audioTrackCountFromSwift() const
{
    return m_audioTracks.size();
}

AudioTrackPrivateAVFObjC& MediaPlayerPrivateAVFoundationObjC::audioTrackFromSwift(size_t index) const
{
    return m_audioTracks[index];
}

size_t MediaPlayerPrivateAVFoundationObjC::videoTrackCountFromSwift() const
{
    return m_videoTracks.size();
}

VideoTrackPrivateAVFObjC& MediaPlayerPrivateAVFoundationObjC::videoTrackFromSwift(size_t index) const
{
    return m_videoTracks[index];
}

size_t MediaPlayerPrivateAVFoundationObjC::textTrackCountFromSwift() const
{
    return m_textTracks.size();
}

AVMediaSelectionOption* MediaPlayerPrivateAVFoundationObjC::outOfBandOptionFromSwift(size_t index) const
{
    if (index >= m_textTracks.size())
        return nil;

    // The option lives as long as the track, which m_textTracks keeps alive.
    auto& textTrack = *m_textTracks[index];
    if (textTrack.textTrackCategory() != InbandTextTrackPrivateAVF::OutOfBand)
        return nil;

    return downcast<OutOfBandTextTrackPrivateAVF>(textTrack).mediaSelectionOption();
}

void MediaPlayerPrivateAVFoundationObjC::setTextTrackModeFromSwift(size_t index, InbandTextTrackPrivateMode mode)
{
    if (index < m_textTracks.size())
        Ref { *m_textTracks[index] }->setMode(mode);
}

#if PLATFORM(IOS_FAMILY)
void MediaPlayerPrivateAVFoundationObjC::createAVAssetForURLWithCookies(const URL& url, NSMutableDictionary *dictionary)
{
    RetainPtr<NSMutableDictionary> options = dictionary;
    if (!PAL::canLoad_AVFoundation_AVURLAssetHTTPCookiesKey()) {
        createAVAssetForURL(url, options.get());
        return;
    }

    auto player = this->player();
    if (!player)
        return;

    player->getRawCookies(url, [weakThis = ThreadSafeWeakPtr { *this }, options = WTF::move(options), url](auto cookies) mutable {
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;

        if (cookies.size()) {
            auto nsCookies = createNSArray(cookies, [](auto& cookie) -> NSHTTPCookie * {
                return cookie.createNSHTTPCookie().autorelease();
            });

            [options setObject:nsCookies.get() forKey:AVURLAssetHTTPCookiesKey];
        }

        protectedThis->createAVAssetForURL(url, options.get());
    });
}
#endif

void MediaPlayerPrivateAVFoundationObjC::createAVAssetForURL(const URL& url, NSMutableDictionary *options)
{
    if (!WebCore::createAssetForURL(this, url, options))
        setNetworkState(MediaPlayer::NetworkState::FormatError);
}

#if PLATFORM(IOS_FAMILY)
void MediaPlayerPrivateAVFoundationObjC::setIOSFamilyAssetOptions(MediaPlayer* player, NSMutableDictionary *options)
{
    if (!PAL::canLoad_AVFoundation_AVURLAssetUseClientURLLoadingExclusively() && PAL::canLoad_AVFoundation_AVURLAssetRequiresCustomURLLoadingKey())
        [options setObject:@YES forKey:AVURLAssetRequiresCustomURLLoadingKey];
    // FIXME: rdar://problem/20354688
    String identifier = player->sourceApplicationIdentifier();
    if (!identifier.isEmpty())
        [options setObject:identifier.createNSString().get() forKey:AVURLAssetClientBundleIdentifierKey];

    String networkInterfaceName = player->mediaPlayerNetworkInterfaceName();
    if (!networkInterfaceName.isEmpty())
        [options setObject:networkInterfaceName.createNSString().get() forKey:AVURLAssetBoundNetworkInterfaceName];
}
#endif

void MediaPlayerPrivateAVFoundationObjC::setAllowedMediaTypes(MediaPlayer* player, NSMutableDictionary *options)
{
    auto allowedMediaContainerTypes = player->allowedMediaContainerTypes();
    if (allowedMediaContainerTypes && PAL::canLoad_AVFoundation_AVURLAssetAllowableTypeCategoriesKey()) {
        auto nsTypes = adoptNS([[NSMutableArray alloc] init]);
        for (auto type : *allowedMediaContainerTypes)
            [nsTypes addObject:UTIFromMIMEType(type).createNSString().get()];
        [options setObject:nsTypes.get() forKey:AVURLAssetAllowableTypeCategoriesKey];
    }

    auto allowedMediaAudioCodecIDs = player->allowedMediaAudioCodecIDs();
    if (allowedMediaAudioCodecIDs && PAL::canLoad_AVFoundation_AVURLAssetAllowableAudioCodecTypesKey()) {
        auto nsTypes = adoptNS([[NSMutableArray alloc] init]);
        for (auto type : *allowedMediaAudioCodecIDs)
            [nsTypes addObject:@(type.value)];
        [options setObject:nsTypes.get() forKey:AVURLAssetAllowableAudioCodecTypesKey];
    }

    auto allowedMediaVideoCodecIDs = player->allowedMediaVideoCodecIDs();
    if (allowedMediaVideoCodecIDs && PAL::canLoad_AVFoundation_AVURLAssetAllowableVideoCodecTypesKey()) {
        auto nsTypes = adoptNS([[NSMutableArray alloc] init]);
        for (auto type : *allowedMediaVideoCodecIDs)
            [nsTypes addObject:@(type.value)];
        [options setObject:nsTypes.get() forKey:AVURLAssetAllowableVideoCodecTypesKey];
    }

    auto allowedMediaCaptionFormatTypes = player->allowedMediaCaptionFormatTypes();
    if (allowedMediaCaptionFormatTypes && PAL::canLoad_AVFoundation_AVURLAssetAllowableCaptionFormatsKey()) {
        auto nsTypes = adoptNS([[NSMutableArray alloc] init]);
        for (auto type : *allowedMediaCaptionFormatTypes)
            [nsTypes addObject:@(type.value)];
        [options setObject:nsTypes.get() forKey:AVURLAssetAllowableCaptionFormatsKey];
    }
}

void MediaPlayerPrivateAVFoundationObjC::createAVURLAsset(NSURL *url, NSMutableDictionary *options)
{
    m_avAsset = adoptNS([PAL::allocAVURLAssetInstance() initWithURL:url options:options]);
}

void MediaPlayerPrivateAVFoundationObjC::attachResourceLoaderSession()
{
    AVAssetResourceLoader *resourceLoader = [m_avAsset resourceLoader];
    resourceLoader.URLSession = (NSURLSession *)adoptNS([[WebCoreNSURLSession alloc] initWithResourceLoader:m_mediaResourceLoader delegate:resourceLoader.URLSessionDataDelegate delegateQueue:resourceLoader.URLSessionDataDelegateQueue]).get();
}

// FIXME: Move setAVPlayerItem to Swift when Swift can hand RunLoop::mainSingleton().dispatch a closure that holds RetainPtrs (no radar: not yet filed).
void MediaPlayerPrivateAVFoundationObjC::setAVPlayerItem(AVPlayerItem *item)
{
    if (!m_avPlayer)
        return;

    if (pthread_main_np()) {
        [m_avPlayer replaceCurrentItemWithPlayerItem:item];
        return;
    }

    RetainPtr<AVPlayer> strongPlayer = m_avPlayer.get();
    RetainPtr<AVPlayerItem> strongItem = item;
    RunLoop::mainSingleton().dispatch([strongPlayer, strongItem] {
        [strongPlayer replaceCurrentItemWithPlayerItem:strongItem.get()];
    });
}

PlatformLayer* MediaPlayerPrivateAVFoundationObjC::platformLayer()
{
    return m_videoLayerManager->videoInlineLayer();
}

#if ENABLE(VIDEO_PRESENTATION_MODE)

void MediaPlayerPrivateAVFoundationObjC::updateVideoFullscreenInlineImage()
{
    updateLastImage([&] {
        RefPtr lastImage = m_lastImage;
        m_videoLayerManager->updateVideoFullscreenInlineImage(lastImage ? lastImage->platformImage() : nullptr);
    });
}

RetainPtr<PlatformLayer> MediaPlayerPrivateAVFoundationObjC::createVideoFullscreenLayer()
{
    return adoptNS([[CALayer alloc] init]);
}

void MediaPlayerPrivateAVFoundationObjC::setVideoFullscreenLayer(PlatformLayer* videoFullscreenLayer, Function<void()>&& completionHandler)
{
    auto completion = [videoFullscreenLayer = retainPtr(videoFullscreenLayer), completionHandler = WTF::move(completionHandler), protectedThis = Ref { *this }] mutable {
        RefPtr lastImage = protectedThis->m_lastImage;
        protectedThis->m_videoLayerManager->setVideoFullscreenLayer(videoFullscreenLayer.get(), WTF::move(completionHandler), lastImage ? lastImage->platformImage() : nullptr);
        protectedThis->updateVideoLayerGravity(ShouldAnimate::Yes);
        protectedThis->updateDisableExternalPlayback();
    };
    if (videoFullscreenLayer)
        updateLastImage(WTF::move(completion));
    else
        completion();
}

void MediaPlayerPrivateAVFoundationObjC::setVideoFullscreenFrame(FloatRect frame)
{
    ALWAYS_LOG(LOGIDENTIFIER, "width = ", frame.size().width(), ", height = ", frame.size().height());
    m_videoLayerManager->setVideoFullscreenFrame(frame);
}

#endif // ENABLE(VIDEO_PRESENTATION_MODE)

void MediaPlayerPrivateAVFoundationObjC::setCurrentMetaData(id items)
{
    m_currentMetaData = checked_objc_cast<NSArray>(items);
}

#if PLATFORM(IOS_FAMILY)
NSArray *MediaPlayerPrivateAVFoundationObjC::timedMetadata() const
{
    if (m_currentMetaData)
        return m_currentMetaData.get();
    return nil;
}

void MediaPlayerPrivateAVFoundationObjC::sceneIdentifierDidChange()
{
#if HAVE(SPATIAL_TRACKING_LABEL)
    updateSpatialTrackingLabel();
#endif
}
#endif

bool MediaPlayerPrivateAVFoundationObjC::playAtHostTime(MonotonicTime hostTime)
{
    if (!metaDataAvailable())
        return false;

    ALWAYS_LOG(LOGIDENTIFIER);

    m_core->swift.play(true, hostTime.toMachAbsoluteTime());

    return true;
}

bool MediaPlayerPrivateAVFoundationObjC::pauseAtHostTime(MonotonicTime hostTime)
{
    if (!metaDataAvailable())
        return false;

    ALWAYS_LOG(LOGIDENTIFIER);

    m_core->swift.pause(true, hostTime.toMachAbsoluteTime());

    return true;
}

bool MediaPlayerPrivateAVFoundationObjC::platformPaused() const
{
    return m_core->swift.isPaused();
}

void MediaPlayerPrivateAVFoundationObjC::startVideoFrameMetadataGathering()
{
    // requestVideoFrameCallback() cares about the /next/ available frame. Pull the current frame from
    // the QueuedVideoOutput so paints of the current frame succeed;
    updateLastPixelBuffer();

    m_currentImageChangedObserver = Observer<void()>::create([weakThis = ThreadSafeWeakPtr { *this }] {
        if (RefPtr protectedThis = weakThis.get()) {
            protectedThis->m_currentImageChangedObserver = nullptr;
            protectedThis->checkNewVideoFrameMetadata();
        }
    });

    if (RefPtr videoOutput = m_videoOutput)
        videoOutput->addCurrentImageChangedObserver(Ref { *m_currentImageChangedObserver });

    m_isGatheringVideoFrameMetadata = true;
}

MediaTime MediaPlayerPrivateAVFoundationObjC::currentTime() const
{
    if (!metaDataAvailable() || !m_avPlayerItem)
        return MediaTime::zeroTime();

    auto sample = m_core->swift.currentTimeSample();
    auto itemTime = m_cachedCurrentTime;
    if (!itemTime.isFinite())
        return MediaTime::zeroTime();

    if (sample.extrapolate)
        itemTime += MediaTime::createWithDouble(sample.elapsed);

    return std::min(std::max(itemTime, MediaTime::zeroTime()), m_cachedDuration);
}

bool MediaPlayerPrivateAVFoundationObjC::setCurrentTimeDidChangeCallback(MediaPlayer::CurrentTimeDidChangeCallback&& callback)
{
    m_currentTimeDidChangeCallback = WTF::move(callback);
    return true;
}

void MediaPlayerPrivateAVFoundationObjC::currentTimeDidChange(const MediaTime& time) const
{
    m_cachedCurrentTime = time;
    if (m_currentTimeDidChangeCallback)
        m_currentTimeDidChangeCallback(time.isFinite() ? time : MediaTime::zeroTime());
}

double MediaPlayerPrivateAVFoundationObjC::rate() const
{
    if (!metaDataAvailable())
        return 0;

    return m_core->swift.requestedRateValue();
}

double MediaPlayerPrivateAVFoundationObjC::effectiveRate() const
{
    if (!metaDataAvailable())
        return 0;

    return m_core->swift.effectiveRate();
}

const PlatformTimeRanges& MediaPlayerPrivateAVFoundationObjC::platformBufferedTimeRanges() const
{
    if (!m_avPlayerItem)
        return PlatformTimeRanges::emptyRanges();

    return m_buffered;
}

// FIXME: Move this to Swift when Swift can reach its core without a counted reference to a weakly held object (no radar: not yet filed).
MediaTime MediaPlayerPrivateAVFoundationObjC::platformMinTimeSeekable() const
{
    return PAL::toMediaTime(m_core->swift.minTimeSeekable());
}

bool MediaPlayerPrivateAVFoundationObjC::trackIsPlayable(AVAssetTrack* track) const
{
    auto player = this->player();
    if (!player)
        return false;

    if (shouldCheckHardwareSupport() && !assetTrackMeetsHardwareDecodeRequirements(track, player->mediaContentTypesRequiringHardwareSupport()))
        return false;

    return trackFormatIsPlayable((__bridge CMFormatDescriptionRef)track.formatDescriptions.firstObject);
}

// FIXME: Move this to Swift when Swift no longer retains the player around each call (no radar: not yet filed).
MediaPlayerPrivateAVFoundation::AssetStatus MediaPlayerPrivateAVFoundationObjC::assetStatus() const
{
    if (!m_avAsset || !m_cachedAssetIsLoaded || loadingMetadata() || m_cachedTracksArePlayable == MediaPlayerAVFoundationCachedAnswer::Unknown
        || m_cachedAssetIsHLS == MediaPlayerAVFoundationCachedAnswer::Unknown || m_cachedAssetIsPlayable == MediaPlayerAVFoundationCachedAnswer::Unknown) {
        auto status = fillAssetStatusCaches();
        if (status != MediaPlayerAVAssetStatusLoaded)
            return status;
    }

    if (m_cachedAssetIsPlayable == MediaPlayerAVFoundationCachedAnswer::Yes && m_cachedTracksArePlayable == MediaPlayerAVFoundationCachedAnswer::Yes)
        return MediaPlayerAVAssetStatusPlayable;

    return MediaPlayerAVAssetStatusLoaded;
}

bool MediaPlayerPrivateAVFoundationObjC::codecIsAllowed(MediaPlayer& player, uint32_t mediaType, uint32_t codec)
{
    auto& allowed = mediaType == kCMMediaType_Video ? player.allowedMediaVideoCodecIDs() : mediaType == kCMMediaType_Audio ? player.allowedMediaAudioCodecIDs() : player.allowedMediaCaptionFormatTypes();
    return !allowed || allowed->contains(FourCC { codec });
}

MediaPlayer::SupportsType MediaPlayerPrivateAVFoundationObjC::canDecodeContentType(const ContentType& type)
{
    return AVAssetMIMETypeCache::singleton().canDecodeType(type.raw());
}

void MediaPlayerPrivateAVFoundationObjC::paintCurrentFrameInContext(GraphicsContext& context, FloatRect rect)
{
    if (!metaDataAvailable() || context.paintingDisabled() || isCurrentPlaybackTargetWireless())
        return;

    BEGIN_BLOCK_OBJC_EXCEPTIONS

    paintWithVideoOutput(context, rect);

    END_BLOCK_OBJC_EXCEPTIONS

    m_videoFrameHasDrawn = true;
}

void MediaPlayerPrivateAVFoundationObjC::paint(GraphicsContext& context, FloatRect rect)
{
    if (!metaDataAvailable() || context.paintingDisabled())
        return;

    // We can ignore the request if we are already rendering to a layer.
    if (currentRenderingMode() == MediaRenderingMode::MediaRenderingToLayer)
        return;

    // paint() is best effort, so only paint if we already have an image generator or video output available.
    if (!hasContextRenderer())
        return;

    paintCurrentFrameInContext(context, rect);
}

HashSet<String> MediaPlayerPrivateAVFoundationObjC::supportedTypes()
{
    return AVAssetMIMETypeCache::singleton().supportedTypes();
}

MediaPlayer::SupportsType MediaPlayerPrivateAVFoundationObjC::canDecodeMIMEType(const String& mimeType)
{
    return AVAssetMIMETypeCache::singleton().canDecodeType(mimeType);
}

#if ENABLE(LEGACY_ENCRYPTED_MEDIA) || ENABLE(ENCRYPTED_MEDIA)
void MediaPlayerPrivateAVFoundationObjC::rememberKeyRequest(const String& keyURI, AVAssetResourceLoadingRequest *avRequest)
{
    m_keyURIToRequestMap.set(keyURI, avRequest);
}

#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
bool MediaPlayerPrivateAVFoundationObjC::fulfillRequestFromCachedKey(const String& keyID, AVAssetResourceLoadingRequest *avRequest)
{
    RefPtr player = this->player();
    if (!player)
        return false;
    auto keyData = player->cachedKeyForKeyId(keyID);
    if (!keyData)
        return false;
    fulfillKeyRequest(avRequest, WTF::toNSData(keyData->span()).get());
    return true;
}
#endif
#endif

#if ENABLE(ENCRYPTED_MEDIA) && HAVE(AVCONTENTKEYSESSION)
void MediaPlayerPrivateAVFoundationObjC::noteKeyIDForKeyURI(const String& keyURI)
{
    RetainPtr keyURIData = [keyURI.createNSString() dataUsingEncoding:NSUTF8StringEncoding allowLossyConversion:YES];
    m_keyID = SharedBuffer::create(keyURIData.get());
    if (auto player = this->player())
        player->initializationDataEncountered("skd"_s, protect(m_keyID)->tryCreateArrayBuffer());
    setWaitingForKey(true);
}
#endif

bool MediaPlayerPrivateAVFoundationObjC::shouldWaitForLoadingOfResource(AVAssetResourceLoadingRequest* avRequest)
{
#if ENABLE(LEGACY_ENCRYPTED_MEDIA) || ENABLE(ENCRYPTED_MEDIA)
    return handleLoadingRequest(this, avRequest);
#else
    UNUSED_PARAM(avRequest);
    return false;
#endif
}

void MediaPlayerPrivateAVFoundationObjC::didCancelLoadingRequest(AVAssetResourceLoadingRequest* avRequest)
{
    ASSERT(isMainThread());

    ALWAYS_LOG(LOGIDENTIFIER);
    if (RefPtr resourceLoader = getResourceLoader(avRequest)) {
        m_targetDispatcher->dispatch([resourceLoader = WTF::move(resourceLoader)] {
            resourceLoader->stopLoading();
        });
    }
}

void MediaPlayerPrivateAVFoundationObjC::didStopLoadingRequest(AVAssetResourceLoadingRequest *avRequest)
{
    ASSERT(isMainThread());

    ALWAYS_LOG(LOGIDENTIFIER);
    if (RefPtr resourceLoader = takeResourceLoader(avRequest))
        m_targetDispatcher->dispatch([resourceLoader = WTF::move(resourceLoader)] { });
}

MediaTime MediaPlayerPrivateAVFoundationObjC::mediaTimeForTimeValue(const MediaTime& timeValue) const
{
    return mediaTimeForTimeValueByValue(timeValue);
}

void MediaPlayerPrivateAVFoundationObjC::processChapterTrackFromSwift(id object)
{
    auto* locale = checked_objc_cast<NSLocale>(object);
    auto player = this->player();

ALLOW_DEPRECATED_DECLARATIONS_BEGIN
    auto chapters = [m_avAsset chapterMetadataGroupsWithTitleLocale:locale containingItemsWithCommonKeys:@[AVMetadataCommonKeyArtwork]];
ALLOW_DEPRECATED_DECLARATIONS_END
    if (!chapters.count)
        return;

    String language = [locale localeIdentifier];
    auto track = m_chapterTracks.ensure(language, [&] {
        auto track = InbandChapterTrackPrivateAVFObjC::create(locale, m_currentTextTrackID++);
        if (player)
            player->addTextTrack(track.get());
        return track;
    }).iterator->value;

    track->processChapters(chapters);
}

FloatSize transformedNaturalSize(AVAssetTrack *track)
{
    return FloatSize(CGSizeApplyAffineTransform([track naturalSize], [track preferredTransform]));
}

void MediaPlayerPrivateAVFoundationObjC::updateRotationSession()
{
    if (!m_avAsset || assetStatus() < MediaPlayerAVAssetStatusLoaded)
        return;

    AffineTransform finalTransform = m_avAsset.get().preferredTransform;
    FloatSize naturalSize;
    // FIXME: Goes when this function moves to Swift, which calls firstEnabledVisibleTrack without adopting its result (no radar: not yet filed).
    if (RetainPtr firstEnabledVideoTrack = adoptNS(WebCore::firstEnabledVisibleTrack(m_avPlayerItem.get(), m_avAsset.get()))) {
        naturalSize = FloatSize(firstEnabledVideoTrack.get().naturalSize);
        finalTransform *= firstEnabledVideoTrack.get().preferredTransform;
    }

    if (finalTransform.isIdentity()) {
        m_imageRotationSession = nullptr;
        return;
    }

    if (m_imageRotationSession
        && m_imageRotationSession->transform()
        && m_imageRotationSession->transform().value() == finalTransform
        && m_imageRotationSession->size() == naturalSize)
        return;

    m_imageRotationSession = makeUnique<ImageRotationSessionVT>(WTF::move(finalTransform), naturalSize, ImageRotationSessionVT::IsCGImageCompatible::Yes);
}

void MediaPlayerPrivateAVFoundationObjC::setTextTrackRepresentation(TextTrackRepresentation* representation)
{
    RetainPtr representationLayer = representation ? representation->platformLayer() : nil;
    m_videoLayerManager->setTextTrackRepresentationLayer(representationLayer.get());
}

#if ENABLE(WEB_AUDIO) && USE(MEDIATOOLBOX)

AudioSourceProvider* MediaPlayerPrivateAVFoundationObjC::audioSourceProvider()
{
    if (!m_provider) {
        RefPtr provider = AudioSourceProviderAVFObjC::create(m_avPlayerItem.get());
        m_provider = provider;
        provider->setAudioTrack(adoptNS(WebCore::firstEnabledAudibleTrack(m_avPlayerItem.get(), m_avAsset.get())));
    }
    return m_provider.get();
}

#endif

std::optional<bool> MediaPlayerPrivateAVFoundationObjC::isCrossOrigin(const SecurityOrigin& origin) const
{
    assertIsMainThread();

    AVAssetResourceLoader *resourceLoader = [m_avAsset resourceLoader];
    WebCoreNSURLSession *session = (WebCoreNSURLSession *)resourceLoader.URLSession;
    if ([session isKindOfClass:[WebCoreNSURLSession class]])
        return [session isCrossOrigin:origin];

    return std::nullopt;
}

void MediaPlayerPrivateAVFoundationObjC::rotateLastPixelBuffer()
{
    if (m_lastPixelBuffer && m_imageRotationSession)
        m_lastPixelBuffer = m_imageRotationSession->rotate(m_lastPixelBuffer.get());
}

void MediaPlayerPrivateAVFoundationObjC::updateLastImage(NOESCAPE UpdateCompletion&& completion)
{
    if (!m_avPlayerItem || readyState() < MediaPlayer::ReadyState::HaveCurrentData) {
        completion();
        return;
    }

    RetainPtr firstEnabledVideoTrack = adoptNS(WebCore::firstEnabledVisibleTrack(m_avPlayerItem.get(), m_avAsset.get()));
    if (!firstEnabledVideoTrack) {
        completion();
        return;
    }

    if (!m_lastImage && !videoOutputHasAvailableFrame()) {
        if (waitForVideoOutputMediaDataWillChange() == UpdateResult::ObjectDestroyed) {
            // NOTE: Do not call the completion handler here, as the `this` pointer is now invalid.
            // This will cause an ASSERT that the completion handler was not called before destruction.
            // This is intentional; this is a ASSERT-able behavior, and should not occur.
            return;
        }
    }

    // Calls to copyPixelBufferForItemTime:itemTimeForDisplay: may return nil if the pixel buffer
    // for the requested time has already been retrieved. In this case, the last valid image (if any)
    // should be displayed.
    if (!updateLastPixelBuffer() && (m_lastImage || !m_lastPixelBuffer)) {
        completion();
        return;
    }

    if (!m_pixelBufferConformer) {
        NSDictionary *attributes = @{ (__bridge NSString *)kCVPixelBufferPixelFormatTypeKey: @(kCVPixelFormatType_32BGRA) };
        lazyInitialize(m_pixelBufferConformer, makeUnique<PixelBufferConformerCV>((__bridge CFDictionaryRef)attributes));
    }

    MonotonicTime start = MonotonicTime::now();

    m_lastImage = m_pixelBufferConformer->createImageFromPixelBuffer(m_lastPixelBuffer.get());

    INFO_LOG(LOGIDENTIFIER, "creating buffer took ", (MonotonicTime::now() - start).seconds());

    completion();
}

void MediaPlayerPrivateAVFoundationObjC::paintWithVideoOutput(GraphicsContext& context, const FloatRect& outputRect)
{
    updateLastImage([&, logIdentifier = LOGIDENTIFIER] {
        RefPtr lastImage = m_lastImage;
        if (!lastImage)
            return;

        INFO_LOG(logIdentifier);

        FloatRect imageRect { FloatPoint::zero(), lastImage->size() };
        context.drawNativeImage(*lastImage, outputRect, imageRect);
    });
}

RefPtr<VideoFrame> MediaPlayerPrivateAVFoundationObjC::videoFrameForCurrentTime()
{
    if (!m_avPlayerItem || readyState() < MediaPlayer::ReadyState::HaveCurrentData)
        return nullptr;

    if (!m_lastPixelBuffer && !videoOutputHasAvailableFrame())
        waitForVideoOutputMediaDataWillChange();

    updateLastPixelBuffer();
    if (!m_lastPixelBuffer)
        return nullptr;
    return VideoFrameCV::create(currentTime(), false, VideoFrame::Rotation::None, RetainPtr { m_lastPixelBuffer });
}

RefPtr<NativeImage> MediaPlayerPrivateAVFoundationObjC::nativeImageForCurrentTime()
{
    RefPtr<NativeImage> returnValue = nullptr;
    updateLastImage([&] {
        returnValue = m_lastImage;
    });
    return returnValue;
}

ColorSpace MediaPlayerPrivateAVFoundationObjC::colorSpace()
{
    ColorSpace colorSpace = ColorSpace::SRGB();
    updateLastImage([&] {
        if (m_lastPixelBuffer)
            colorSpace = ColorSpace(createCGColorSpaceForCVPixelBuffer(m_lastPixelBuffer.get()));
    });
    return colorSpace;
}

auto MediaPlayerPrivateAVFoundationObjC::waitForVideoOutputMediaDataWillChange() -> UpdateResult
{
    if (m_waitForVideoOutputMediaDataWillChangeTimedOut)
        return UpdateResult::Failed;

    // Wait for 1 second.
    MonotonicTime start = MonotonicTime::now();

    std::optional<RunLoop::Timer> timeoutTimer;

    if (!m_runLoopNestingLevel) {
        m_waitForVideoOutputMediaDataWillChangeObserver = Observer<void()>::create([weakThis = ThreadSafeWeakPtr { *this }] {
            if (RefPtr protectedThis = weakThis.get(); protectedThis && protectedThis->m_runLoopNestingLevel)
                RunLoop::mainSingleton().stop();
        });
        if (RefPtr videoOutput = m_videoOutput)
            videoOutput->addCurrentImageChangedObserver(Ref { *m_waitForVideoOutputMediaDataWillChangeObserver });

        timeoutTimer.emplace(RunLoop::mainSingleton(), "MediaPlayerPrivateAVFoundationObjC::TimeoutTimer"_s, [&] {
            RunLoop::mainSingleton().stop();
        });
        timeoutTimer->startOneShot(1_s);
    }

    auto weakThis = ThreadSafeWeakPtr { *this };
    ++m_runLoopNestingLevel;
    RunLoop::run();
    if (!weakThis.get())
        return UpdateResult::ObjectDestroyed;

    --m_runLoopNestingLevel;

    if (m_runLoopNestingLevel) {
        RunLoop::mainSingleton().stop();
        return UpdateResult::Failed;
    }

    bool satisfied = timeoutTimer->isActive();
    if (!satisfied) {
        ERROR_LOG(LOGIDENTIFIER, "timed out");
        m_waitForVideoOutputMediaDataWillChangeTimedOut = true;
        return UpdateResult::TimedOut;
    }

    INFO_LOG(LOGIDENTIFIER, "waiting for videoOutput took ", (MonotonicTime::now() - start).seconds());
    return UpdateResult::Succeeded;
}

#if ENABLE(LEGACY_ENCRYPTED_MEDIA)

RetainPtr<AVAssetResourceLoadingRequest> MediaPlayerPrivateAVFoundationObjC::takeRequestForKeyURI(const String& keyURI)
{
    return m_keyURIToRequestMap.take(keyURI);
}

RefPtr<LegacyCDMSession> MediaPlayerPrivateAVFoundationObjC::createSession(const String& keySystem, LegacyCDMSessionClient& client)
{
    if (!keySystemIsSupported(keySystem))
        return nullptr;
    RefPtr session = CDMSessionAVFoundationObjC::create(this, client);
    m_session = *session;
    return WTF::move(session);
}

#endif

#if ENABLE(ENCRYPTED_MEDIA)
RefPtr<CDMInstanceFairPlayStreamingAVFObjC> MediaPlayerPrivateAVFoundationObjC::newFairPlayInstance(CDMInstance& instance) const
{
#if HAVE(AVCONTENTKEYSESSION)
    auto* fpsInstance = dynamicDowncast<CDMInstanceFairPlayStreamingAVFObjC>(instance);
    if (!fpsInstance || fpsInstance == m_cdmInstance)
        return nullptr;
    return fpsInstance;
#else
    UNUSED_PARAM(instance);
    return nullptr;
#endif
}

void MediaPlayerPrivateAVFoundationObjC::addContentKeyRecipientFromSwift(AVContentKeySession *session) const
{
    [session addContentKeyRecipient:m_avAsset.get()];
}
#endif

void MediaPlayerPrivateAVFoundationObjC::storeCurrentTextTrackFromSwift(InbandTextTrackPrivateAVF* track)
{
    m_currentTextTrack = track;
}

bool MediaPlayerPrivateAVFoundationObjC::isCurrentTextTrackFromSwift(const InbandTextTrackPrivateAVF* track) const
{
    return m_currentTextTrack.get() == track;
}

bool MediaPlayerPrivateAVFoundationObjC::textTrackHasOptionFromSwift(size_t index, AVMediaSelectionOption *option) const
{
    RefPtr track = textTrackAt(index);
    return track && [textTrackOptionFromSwift(*track) isEqual:option];
}

void MediaPlayerPrivateAVFoundationObjC::setClosedCaptionDisplayEnabledFromSwift(bool enabled) const
{
    ALLOW_DEPRECATED_DECLARATIONS_BEGIN
    [m_avPlayer setClosedCaptionDisplayEnabled:enabled];
    ALLOW_DEPRECATED_DECLARATIONS_END
}

AVMediaSelectionOption* MediaPlayerPrivateAVFoundationObjC::textTrackOptionFromSwift(InbandTextTrackPrivateAVF& textTrack) const
{
    switch (textTrack.textTrackCategory()) {
    case InbandTextTrackPrivateAVF::LegacyClosedCaption:
        return nil;
    case InbandTextTrackPrivateAVF::OutOfBand:
        return downcast<OutOfBandTextTrackPrivateAVF>(textTrack).mediaSelectionOption();
    case InbandTextTrackPrivateAVF::InBand:
        return downcast<InbandTextTrackPrivateAVFObjC>(textTrack).mediaSelectionOption();
    }
    return nil;
}

NSArray *MediaPlayerPrivateAVFoundationObjC::playableLegibleOptionsFromSwift(AVMediaSelectionGroup *group) const
{
    return [PAL::getAVMediaSelectionGroupClassSingleton() playableMediaSelectionOptionsFromArray:[group options]];
}

void MediaPlayerPrivateAVFoundationObjC::appendTextTrackFromSwift(AVMediaSelectionGroup *group, AVMediaSelectionOption *option)
{
    InbandTextTrackPrivateAVF::ModeChangedCallback&& modeChangedCallback = [weakThis = ThreadSafeWeakPtr { *this }] {
        if (RefPtr protectedThis = weakThis)
            protectedThis->configureInbandTracks();
    };

    if ([option outOfBandSource]) {
        m_textTracks.append(OutOfBandTextTrackPrivateAVF::create(option, m_currentTextTrackID++, WTF::move(modeChangedCallback)));
        m_textTracks.last()->setHasBeenReported(true); // Ignore out-of-band tracks that we passed to AVFoundation so we do not double-count them
        return;
    }

    m_textTracks.append(InbandTextTrackPrivateAVFObjC::create(group, option, m_currentTextTrackID++, InbandTextTrackPrivate::CueFormat::Generic, WTF::move(modeChangedCallback)));
}

void MediaPlayerPrivateAVFoundationObjC::removeTextTrackFromSwift(size_t index)
{
    if (RefPtr player = this->player())
        player->removeTextTrack(Ref { *m_textTracks[index] });
    m_textTracks.removeAt(index);
}

void MediaPlayerPrivateAVFoundationObjC::reportTextTracksFromSwift()
{
    processNewAndRemovedTextTracks();
}

void MediaPlayerPrivateAVFoundationObjC::addCurrentImageChangedObserversFromSwift(QueuedVideoOutput& videoOutput)
{
    if (RefPtr observer = m_currentImageChangedObserver)
        videoOutput.addCurrentImageChangedObserver(*observer);
    if (RefPtr observer = m_waitForVideoOutputMediaDataWillChangeObserver)
        videoOutput.addCurrentImageChangedObserver(*observer);
}

// FIXME: Move this forwarder to Swift when an @cxx @implementation member can take Objective-C typed parameters (no radar: not yet filed).
void MediaPlayerPrivateAVFoundationObjC::processCue(NSArray *attributedStrings, NSArray *nativeSamples, const MediaTime& time)
{
    WebCore::processCue(this, attributedStrings, nativeSamples, time);
}

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
#if PLATFORM(IOS_FAMILY)
static RetainPtr<NSString> externalDeviceDisplayNameForPlayer(AVPlayer *player)
{
#if HAVE(MEDIAEXPERIENCE_AVSYSTEMCONTROLLER)
    if (!PAL::isAVFoundationFrameworkAvailable())
        return nil;

    if (auto context = PAL::OutputContext::sharedAudioPresentationOutputContext())
        return context->deviceName().createNSString();

    if (player.externalPlaybackType != AVPlayerExternalPlaybackTypeAirPlay)
        return nil;

    auto pickableRoutes = adoptCF(MRMediaRemoteCopyPickableRoutes());
    if (!pickableRoutes || !CFArrayGetCount(pickableRoutes.get()))
        return nil;

    RetainPtr<NSString> displayName = nil;
    // FIXME: Remove the suppression once https://github.com/llvm/llvm-project/pull/230818 is deployed (rdar://189710680).
    for (SUPPRESS_UNRETAINED_LOCAL NSDictionary *pickableRoute in (__bridge NSArray *)pickableRoutes.get()) {
        if (![pickableRoute[AVController_RouteDescriptionKey_RouteCurrentlyPicked] boolValue])
            continue;

        displayName = pickableRoute[AVController_RouteDescriptionKey_RouteName];

        NSString *routeName = pickableRoute[AVController_RouteDescriptionKey_AVAudioRouteName];
        if (![routeName isEqualToString:@"Speaker"] && ![routeName isEqualToString:@"HDMIOutput"])
            break;

        // The route is a speaker or HDMI out, override the name to be the localized device model.
        RetainPtr localizedDeviceModelName = localizedDeviceModel().createNSString();

        // In cases where a route with that name already exists, prefix the name with the model.
        BOOL includeLocalizedDeviceModelName = NO;
        // FIXME: Remove the suppression once https://github.com/llvm/llvm-project/pull/230818 is deployed (rdar://189710680).
        for (SUPPRESS_UNRETAINED_LOCAL NSDictionary *otherRoute in (__bridge NSArray *)pickableRoutes.get()) {
            if (otherRoute == pickableRoute)
                continue;

            if ([otherRoute[AVController_RouteDescriptionKey_RouteName] rangeOfString:displayName.get()].location != NSNotFound) {
                includeLocalizedDeviceModelName = YES;
                break;
            }
        }

        if (includeLocalizedDeviceModelName)
            displayName = adoptNS([[NSString alloc] initWithFormat:@"%@ %@", localizedDeviceModelName.get(), displayName.get()]);
        else
            displayName = localizedDeviceModelName;

        break;
    }

    return displayName;
#else
    UNUSED_PARAM(player);
    return nil;
#endif
}
#endif

#if PLATFORM(IOS_FAMILY)
String MediaPlayerPrivateAVFoundationObjC::externalDeviceDisplayName() const
{
    return externalDeviceDisplayNameForPlayer(m_avPlayer.get()).get();
}
#endif

OptionSet<MediaPlaybackTargetType> MediaPlayerPrivateAVFoundationObjC::supportedPlaybackTargetTypes() const
{
    return MediaPlayerPrivateAVFoundationObjC::playbackTargetTypes();
}

OptionSet<MediaPlaybackTargetType> MediaPlayerPrivateAVFoundationObjC::playbackTargetTypes()
{
    return { MediaPlaybackTargetType::AVOutputContext, MediaPlaybackTargetType::Mock };
}

void MediaPlayerPrivateAVFoundationObjC::setWirelessPlaybackTarget(MoveOnlyArgument<Ref<MediaPlaybackTarget>> targetArgument)
{
    Ref target = targetArgument.take();
#if !PLATFORM(IOS_FAMILY) || ENABLE(WIRELESS_PLAYBACK_MEDIA_PLAYER)
    m_playbackTarget = target.copyRef();

#if !PLATFORM(IOS_FAMILY)
    m_outputContext = is<MediaPlaybackTargetCocoa>(target) ? downcast<MediaPlaybackTargetCocoa>(target.get()).outputContext() : nullptr;
#endif

    INFO_LOG(LOGIDENTIFIER);

    if (!target->hasActiveRoute())
        setShouldPlayToPlaybackTarget(false);
#else
    UNUSED_PARAM(target);
#endif // !PLATFORM(IOS_FAMILY) || ENABLE(WIRELESS_PLAYBACK_MEDIA_PLAYER)
}

void MediaPlayerPrivateAVFoundationObjC::queuePlaybackTargetIsWirelessDidChange()
{
    if (RefPtr player = this->player()) {
        player->queueTaskOnEventLoop([weakThis = ThreadSafeWeakPtr { *this }] {
            if (RefPtr protectedThis = weakThis)
                protectedThis->playbackTargetIsWirelessDidChange();
        });
    }
}

#endif

#if ENABLE(DATACUE_VALUE)
static const AtomString& metadataType(NSString *avMetadataKeySpace)
{
    static MainThreadNeverDestroyed<const AtomString> quickTimeUserData("com.apple.quicktime.udta"_s);
    static MainThreadNeverDestroyed<const AtomString> isoUserData("org.mp4ra"_s);
    static MainThreadNeverDestroyed<const AtomString> quickTimeMetadata("com.apple.quicktime.mdta"_s);
    static MainThreadNeverDestroyed<const AtomString> iTunesMetadata("com.apple.itunes"_s);
    static MainThreadNeverDestroyed<const AtomString> id3Metadata("org.id3"_s);
    static MainThreadNeverDestroyed<const AtomString> hlsDateRangeMetadata("com.apple.quicktime.HLS"_s);

    if ([avMetadataKeySpace isEqualToString:AVMetadataKeySpaceQuickTimeUserData])
        return quickTimeUserData;
    if ([avMetadataKeySpace isEqualToString:AVMetadataKeySpaceISOUserData])
        return isoUserData;
    if ([avMetadataKeySpace isEqualToString:AVMetadataKeySpaceQuickTimeMetadata])
        return quickTimeMetadata;
    if ([avMetadataKeySpace isEqualToString:AVMetadataKeySpaceiTunes])
        return iTunesMetadata;
    if ([avMetadataKeySpace isEqualToString:AVMetadataKeySpaceID3])
        return id3Metadata;
    if ([avMetadataKeySpace isEqualToString:AVMetadataKeySpaceHLSDateRange])
        return hlsDateRangeMetadata;

    return emptyAtom();
}

void MediaPlayerPrivateAVFoundationObjC::addMetadataCue(InbandMetadataTextTrackPrivateAVF& metadataTrack, AVMetadataItem *item, const MediaTime& start, const MediaTime& end)
{
    AtomString type = nullAtom();
    if (item.keySpace)
        type = metadataType(item.keySpace);

    metadataTrack.addDataCue(start, end, SerializedPlatformDataCue::create(SerializedPlatformDataCueValue { item }), type);
}
#endif

// FIXME: Move these two forwarders to Swift when an @cxx @implementation member can take Objective-C typed parameters (no radar: not yet filed).
void MediaPlayerPrivateAVFoundationObjC::metadataGroupDidArrive(const RetainPtr<NSArray>& groups, const MediaTime& currentTime)
{
    WebCore::metadataGroupDidArrive(this, groups.get(), currentTime);
}

void MediaPlayerPrivateAVFoundationObjC::metadataDidArrive(const RetainPtr<NSArray>& metadata, const MediaTime& mediaTime)
{
    WebCore::metadataDidArrive(this, metadata.get(), mediaTime);
}

auto MediaPlayerPrivateAVFoundationObjC::asyncVideoPlaybackQualityMetrics() -> Ref<VideoPlaybackQualityMetricsPromise>
{
    assertIsMainThread();

    static NeverDestroyed<Ref<WorkQueue>> metricsWorkQueue = WorkQueue::create("VideoPlaybackQualityMetrics"_s, WorkQueue::QOS::Background);

    if (!m_videoLayer)
        return VideoPlaybackQualityMetricsPromise::createAndReject(PlatformMediaError::NotSupportedError);
    // FIXME: Move asyncVideoPlaybackQualityMetrics to Swift when Swift can create and resolve a NativePromise (no radar: not yet filed).
    return invokeAsync(metricsWorkQueue.get(), [protectedThis = Ref { *this }, protectedVideoLayer = m_videoLayer] {
        if (auto metrics = WebCore::videoPlaybackQualityMetricsOfLayer(protectedVideoLayer.get()))
            return VideoPlaybackQualityMetricsPromise::createAndResolve(WTF::move(*metrics));
        return VideoPlaybackQualityMetricsPromise::createAndReject(PlatformMediaError::NotSupportedError);
    });
}

bool MediaPlayerPrivateAVFoundationObjC::performTaskAtTime(MoveOnlyArgument<WTF::Function<void(const MediaTime&)>> task, MediaTime time)
{
    if (!m_avPlayer)
        return false;

    if (m_timeObserver)
        [m_avPlayer removeTimeObserver:m_timeObserver.get()];

    m_timeObserver = [m_avPlayer addBoundaryTimeObserverForTimes:@[[NSValue valueWithCMTime:PAL::toCMTime(time)]] queue:mainDispatchQueueSingleton() usingBlock:makeBlockPtr([task = task.take(), avPlayer = m_avPlayer] {
        task(PAL::toMediaTime([avPlayer currentTime]));
    }).get()];
    return true;
}

#if HAVE(SPATIAL_TRACKING_LABEL)
String MediaPlayerPrivateAVFoundationObjC::defaultSpatialTrackingLabel() const
{
    return m_defaultSpatialTrackingLabel;
}

void MediaPlayerPrivateAVFoundationObjC::setDefaultSpatialTrackingLabel(const String& defaultSpatialTrackingLabel)
{
    if (m_defaultSpatialTrackingLabel == defaultSpatialTrackingLabel)
        return;
    m_defaultSpatialTrackingLabel = defaultSpatialTrackingLabel;
    updateSpatialTrackingLabel();
}

String MediaPlayerPrivateAVFoundationObjC::spatialTrackingLabel() const
{
    return m_spatialTrackingLabel;
}

void MediaPlayerPrivateAVFoundationObjC::setSpatialTrackingLabel(const String& spatialTrackingLabel)
{
    if (m_spatialTrackingLabel == spatialTrackingLabel)
        return;
    m_spatialTrackingLabel = spatialTrackingLabel;
    updateSpatialTrackingLabel();
}

void MediaPlayerPrivateAVFoundationObjC::updateSpatialTrackingLabel()
{
    assertIsMainThread();

    if (!m_avPlayer)
        return;

    auto player = this->player();
    if (!player)
        return;

#if HAVE(SPATIAL_AUDIO_EXPERIENCE)
    if (player->prefersSpatialAudioExperience()) {
        RetainPtr experience = createSpatialAudioExperienceWithOptions({
            .hasLayer = !!m_videoLayer,
            .hasTarget = !!m_videoTarget,
            .isVisible = pageIsVisible(),
            .soundStageSize = player->soundStageSize(),
            .sceneIdentifier = player->sceneIdentifier(),
#if HAVE(SPATIAL_TRACKING_LABEL)
            .spatialTrackingLabel = m_spatialTrackingLabel,
#endif
        });
        ALWAYS_LOG(LOGIDENTIFIER, "Setting spatialAudioExperience: ", spatialAudioExperienceDescription(experience.get()));
        [m_avPlayer setIntendedSpatialAudioExperience:experience.get()];

        if (RefPtr client = player->messageClientForTesting())
            client->sendInternalMessage({ "media-player-spatial-experience-change"_s, spatialAudioExperienceDescription(experience.get()) });

        return;
    }
#endif

    if (!m_spatialTrackingLabel.isNull()) {
        ALWAYS_LOG(LOGIDENTIFIER, "Explicitly set STSLabel: ", m_spatialTrackingLabel);
        [m_avPlayer _setSTSLabel:m_spatialTrackingLabel.createNSString().get()];
        return;
    }

    if (m_videoLayer && pageIsVisible()) {
        // If the media player has a renderer, and that renderer belongs to a page that is visible,
        // then let AVPlayer manage setting the spatial tracking label in its AVPlayerLayer itself;
        ALWAYS_LOG(LOGIDENTIFIER, "No videoLayer, set STSLabel: nil");
        [m_avPlayer _setSTSLabel:nil];
        return;
    }

    if (!m_defaultSpatialTrackingLabel.isNull()) {
        // If a default spatial tracking label was explicitly set, use it.
        ALWAYS_LOG(LOGIDENTIFIER, "Default STSLabel: ", m_defaultSpatialTrackingLabel);
        [m_avPlayer _setSTSLabel:m_defaultSpatialTrackingLabel.createNSString().get()];
        return;
    }

    // If there is no AVPlayerLayer, and no default spatial tracking label is available, use the session's spatial tracking label.
    AVAudioSession *session = [PAL::getAVAudioSessionClassSingleton() sharedInstance];
    ALWAYS_LOG(LOGIDENTIFIER, "AVAudioSession label: ", session.spatialTrackingLabel);
    [m_avPlayer _setSTSLabel:session.spatialTrackingLabel];
}
#endif

void MediaPlayerPrivateAVFoundationObjC::setVideoTarget(const PlatformVideoTarget& videoTarget)
{
#if ENABLE(LINEAR_MEDIA_PLAYER)
    assertIsMainThread();

    if (m_videoTarget.get() == videoTarget.get())
        return;

    ALWAYS_LOG(LOGIDENTIFIER, !!videoTarget);
    if (m_videoTarget)
        [m_avPlayer removeVideoTarget:m_videoTarget];

    m_videoTarget = videoTarget;
    updateLayerAttachment();

    if (m_videoTarget)
        [m_avPlayer addVideoTarget:m_videoTarget];
#else
    UNUSED_PARAM(videoTarget);
#endif
}

Ref<WebCoreAVFResourceLoader> MediaPlayerPrivateAVFoundationObjC::ensureAVFResourceLoader(AVAssetResourceLoadingRequest *loadingRequest)
{
    Locker locker { m_resourceLoaderMapLock };
    auto addResult = m_resourceLoaderMap.ensure(loadingRequest, [&] {
        auto resourceLoader = WebCoreAVFResourceLoader::create(this, loadingRequest, m_mediaResourceLoader.copyRef(), m_targetDispatcher);
#if !RELEASE_LOG_DISABLED
        resourceLoader->setLogIdentifier(childLogIdentifier(m_logIdentifier, ++m_childIdentifierSeed));
#endif
        m_targetDispatcher->dispatch([resourceLoader = resourceLoader.copyRef()] {
            resourceLoader->startLoading();
        });
        return resourceLoader;
    });
    return addResult.iterator->value;
}

void MediaPlayerPrivateAVFoundationObjC::forEachResourceLoader(NOESCAPE const Function<void(WebCoreAVFResourceLoader&)>& callable) const
{
    auto resourceLoaders = [&] {
        Locker locker { m_resourceLoaderMapLock };
        return copyToVector(m_resourceLoaderMap.values());
    }();
    for (auto& loader : resourceLoaders)
        callable(loader);
}

void MediaPlayerPrivateAVFoundationObjC::addResourceLoader(AVAssetResourceLoadingRequest *key, Ref<WebCoreAVFResourceLoader>&& loader)
{
    Locker locker { m_resourceLoaderMapLock };
    m_resourceLoaderMap.add(key, WTF::move(loader));
}

RefPtr<WebCoreAVFResourceLoader> MediaPlayerPrivateAVFoundationObjC::getResourceLoader(AVAssetResourceLoadingRequest *key) const
{
    Locker locker { m_resourceLoaderMapLock };
    return m_resourceLoaderMap.get(key);
}

RefPtr<WebCoreAVFResourceLoader> MediaPlayerPrivateAVFoundationObjC::takeResourceLoader(AVAssetResourceLoadingRequest *key)
{
    Locker locker { m_resourceLoaderMapLock };
    return m_resourceLoaderMap.take(key);
}



// MediaPlayerAVFoundationHost

Ref<MediaPlayerAVFoundationHost> MediaPlayerAVFoundationHost::create(MediaPlayerPrivateAVFoundationObjC& player)
{
    return adoptRef(*new MediaPlayerAVFoundationHost(player));
}

MediaPlayerAVFoundationHost::MediaPlayerAVFoundationHost(MediaPlayerPrivateAVFoundationObjC& player)
    : m_player(player)
{
}

MediaPlayerAVFoundationHost::~MediaPlayerAVFoundationHost() = default;

void MediaPlayerAVFoundationHost::queueChange(uint64_t identifier) const
{
    RefPtr player = m_player.get();
    if (!player)
        return;
    player->queueTaskOnEventLoop([weakPlayer = ThreadSafeWeakPtr { *player }, identifier] {
        RefPtr player = weakPlayer.get();
        if (!player)
            return;
        ScriptDisallowedScope::InMainThread scriptDisallowedScope;
        player->m_core->swift.applyChange(identifier);
    });
}

void MediaPlayerAVFoundationHost::metadataLoadingCompleted() const
{
    if (RefPtr player = m_player.get()) {
        player->queueTaskOnEventLoop([player] {
            player->metadataLoaded();
        });
    }
}

void MediaPlayerAVFoundationHost::queueChapterTracks() const
{
    if (RefPtr player = m_player) {
        player->queueTaskOnEventLoop([player = WTF::move(player)] {
            player->processChapterTracks();
        });
    }
}

bool MediaPlayerAVFoundationHost::ensureAVFResourceLoader(AVAssetResourceLoadingRequest *loadingRequest) const
{
    RefPtr player = m_player;
    if (!player)
        return false;
    player->ensureAVFResourceLoader(loadingRequest);
    return true;
}

bool MediaPlayerAVFoundationHost::scheduleShouldWaitForLoadingOfResource(AVAssetResourceLoadingRequest *loadingRequest) const
{
    RefPtr player = m_player;
    if (!player)
        return false;

    ensureOnMainThread([weakPlayer = m_player, loadingRequest = retainPtr(loadingRequest)] mutable {
        if (RefPtr player = weakPlayer) {
            player->queueTaskOnEventLoop([player = WTF::move(player), loadingRequest = WTF::move(loadingRequest)] {
                if (!player->shouldWaitForLoadingOfResource(loadingRequest.get()))
                    [loadingRequest finishLoadingWithError:nil];
            });
        }
    });

    return true;
}

void MediaPlayerAVFoundationHost::scheduleDidCancelLoadingRequest(AVAssetResourceLoadingRequest *loadingRequest) const
{
    ensureOnMainThread([weakPlayer = m_player, loadingRequest = retainPtr(loadingRequest)] mutable {
        if (RefPtr player = weakPlayer) {
            player->queueTaskOnEventLoop([player = WTF::move(player), loadingRequest = WTF::move(loadingRequest)] {
                ScriptDisallowedScope::InMainThread scriptDisallowedScope;

                player->didCancelLoadingRequest(loadingRequest.get());
            });
        }
    });
}

#if HAVE(AVPLAYER_RESOURCE_CONSERVATION_LEVEL)
// MediaPlayerPrivateAVFoundation.swift's setBufferingPolicy passes the policy's value as the level.
static_assert(static_cast<size_t>(MediaPlayer::BufferingPolicy::Default) == AVPlayerResourceConservationLevelNone, "MediaPlayer::BufferingPolicy::Default is not AVPlayerResourceConservationLevelNone as expected");
static_assert(static_cast<size_t>(MediaPlayer::BufferingPolicy::LimitReadAhead) == AVPlayerResourceConservationLevelReduceReadAhead, "MediaPlayer::BufferingPolicy::LimitReadAhead is not AVPlayerResourceConservationLevelReduceReadAhead as expected");
static_assert(static_cast<size_t>(MediaPlayer::BufferingPolicy::MakeResourcesPurgeable) == AVPlayerResourceConservationLevelReuseActivePlayerResources, "MediaPlayer::BufferingPolicy::MakeResourcesPurgeable is not AVPlayerResourceConservationLevelReuseActivePlayerResources as expected");
static_assert(static_cast<size_t>(MediaPlayer::BufferingPolicy::PurgeResources) == AVPlayerResourceConservationLevelRecycleBuffer, "MediaPlayer::BufferingPolicy::PurgeResources is not AVPlayerResourceConservationLevelRecycleBuffer as expected");
#endif

} // namespace WebCore

@implementation WebCoreAVFMovieObserver

- (id)initWithPlayer:(ThreadSafeWeakPtr<MediaPlayerPrivateAVFoundationObjC>&&)player
{
    self = [super init];
    if (!self)
        return nil;
    m_player = WTF::move(player);
    return self;
}

- (void)disconnect
{
    m_player = nullptr;
}

- (void)legibleOutput:(id)output didOutputAttributedStrings:(NSArray *)strings nativeSampleBuffers:(NSArray *)nativeSamples forItemTime:(CMTime)itemTime
{
    UNUSED_PARAM(output);

    ensureOnMainThread([self, strongSelf = retainPtr(self), strings = retainPtr(strings), nativeSamples = retainPtr(nativeSamples), itemTime] mutable {
        if (RefPtr player = m_player.get()) {
            player->queueTaskOnEventLoop([player = WTF::move(player), strings = WTF::move(strings), nativeSamples = WTF::move(nativeSamples), itemTime] {
                ScriptDisallowedScope::InMainThread scriptDisallowedScope;

                MediaTime time = std::max(PAL::toMediaTime(itemTime), MediaTime::zeroTime());
                player->processCue(strings.get(), nativeSamples.get(), time);
            });
        }
    });
}

- (void)outputSequenceWasFlushed:(id)output
{
    UNUSED_PARAM(output);

    ensureOnMainThread([self, strongSelf = retainPtr(self)] {
        if (RefPtr player = m_player.get()) {
            player->queueTaskOnEventLoop([player = WTF::move(player)] {
                player->flushCues();
            });
        }
    });
}

- (void)metadataOutput:(AVPlayerItemMetadataOutput *)output didOutputTimedMetadataGroups:(NSArray<AVTimedMetadataGroup *> *)metadataGroups fromPlayerItemTrack:(AVPlayerItemTrack *)track
{
    RELEASE_ASSERT(isMainThread());
    UNUSED_PARAM(output);
    UNUSED_PARAM(track);

    if (!metadataGroups)
        return;

    if (RefPtr player = m_player.get()) {
        player->queueTaskOnEventLoop([player, metadataGroups = retainPtr(metadataGroups), currentTime = player->currentTime()] {
            ScriptDisallowedScope::InMainThread scriptDisallowedScope;

            for (AVTimedMetadataGroup *group in metadataGroups.get())
                player->metadataDidArrive(retainPtr(group.items), currentTime);
        });
    }
}

- (void)metadataCollector:(AVPlayerItemMetadataCollector *)metadataCollector didCollectDateRangeMetadataGroups:(NSArray<AVDateRangeMetadataGroup *> *)metadataGroups indexesOfNewGroups:(NSIndexSet *)indexesOfNewGroups indexesOfModifiedGroups:(NSIndexSet *)indexesOfModifiedGroups
{
    RELEASE_ASSERT(isMainThread());
    UNUSED_PARAM(metadataCollector);
    UNUSED_PARAM(indexesOfNewGroups);
    UNUSED_PARAM(indexesOfModifiedGroups);

    if (!metadataGroups)
        return;

    if (RefPtr player = m_player.get()) {
        player->queueTaskOnEventLoop([player, metadataGroups = retainPtr(metadataGroups), currentTime = player->currentTime()] {
            player->metadataGroupDidArrive(metadataGroups, currentTime);
        });
    }
}
@end

#endif
