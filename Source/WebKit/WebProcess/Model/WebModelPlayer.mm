/*
 * Copyright (C) 2021-2023 Apple Inc. All rights reserved.
 * Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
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
#import "WebModelPlayer.h"

#if ENABLE(GPU_PROCESS_MODEL) && ENABLE(GPU_PROCESS_WEBGPU_SWIFT)

#import "Mesh.h"
#import "ModelProcessModelPlayerTransformState.h"
#import "RemoteGPUProxy.h"
#import "WKStageModeOrbitSimulator.h"
#import <WebCore/Chrome.h>
#import <WebCore/ContentsFormat.h>
#import <WebCore/Document.h>
#import <WebCore/EventLoop.h>
#import <WebCore/GPU.h>
#import <WebCore/GraphicsLayer.h>
#import <WebCore/GraphicsLayerContentsDisplayDelegate.h>
#import <WebCore/ImageBuffer.h>
#import <WebCore/ModelPlayerAnimationState.h>
#import <WebCore/ModelPlayerGraphicsLayerConfiguration.h>
#import <WebCore/ModelPlayerTransformState.h>
#import <WebCore/Page.h>
#import <WebCore/PlatformCALayer.h>
#import <WebCore/PlatformCALayerDelegatedContents.h>
#import <WebCore/PlatformDynamicRangeLimit.h>
#import <WebCore/PlatformScreen.h>
#import <WebCore/ScreenProperties.h>
#import <wtf/RetainPtr.h>
#import <wtf/cocoa/SpanCocoa.h>

#if ENABLE(SPATIAL_PORTAL)
#import "GraphicsLayerCARemote.h"
#import "Logging.h"
#import "PlatformCALayerRemote.h"
#import "RemoteLayerBackingStore.h"
#endif

namespace WebKit {

ModelDisplayBufferDisplayDelegate::~ModelDisplayBufferDisplayDelegate() = default;

void ModelDisplayBufferDisplayDelegate::setDelegatedContents(WebCore::PlatformCALayer& layer)
{
    layer.setDelegatedContents({ MachSendRight { m_displayBuffer }, { } });
}

Ref<WebModelPlayer> WebModelPlayer::create(WebCore::Page& page, WebCore::ModelPlayerClient& client)
{
    return adoptRef(*new WebModelPlayer(page, client));
}

WebModelPlayer::WebModelPlayer(WebCore::Page& page, WebCore::ModelPlayerClient& client)
: m_client { client }
, m_id { WebCore::ModelPlayerIdentifier::generate() }
, m_page(page)
{
    createState();

#if HAVE(SUPPORT_HDR_DISPLAY) && ENABLE(PIXEL_FORMAT_RGBA16F)
    updateScreenHeadroomFromPage();

    if (RefPtr document = page.localTopDocument()) {
        lazyInitialize(m_screenPropertiesChangedObserver, ScreenPropertiesChangedObserver::create([weakThis = ThreadSafeWeakPtr { *this }](WebCore::PlatformDisplayID displayID) {
            RefPtr protectedThis { weakThis };
            if (!protectedThis)
                return;
            auto platformScreen = WebCore::PlatformScreen::singleton();
            if (auto* data = platformScreen->screenData(displayID))
                protectedThis->updateScreenHeadroom(data->currentEDRHeadroom, data->suppressEDR);
        }));

        document->addScreenPropertiesChangedObserver(*m_screenPropertiesChangedObserver);
    }
#endif
}

WebModelPlayer::~WebModelPlayer()
{
    destroyState();
}

void WebModelPlayer::getCamera(CompletionHandler<void(std::optional<WebCore::HTMLModelElementCamera>&&)>&&)
{
}

void WebModelPlayer::setCamera(WebCore::HTMLModelElementCamera, CompletionHandler<void(bool success)>&&)
{
}

void WebModelPlayer::isPlayingAnimation(WebCore::NodeIdentifier, CompletionHandler<void(std::optional<bool>&&)>&&)
{
}

void WebModelPlayer::setAnimationIsPlaying(WebCore::NodeIdentifier, bool, CompletionHandler<void(bool success)>&&)
{
}

void WebModelPlayer::isLoopingAnimation(WebCore::NodeIdentifier nodeID, CompletionHandler<void(std::optional<bool>&&)>&& completion)
{
    completion(hostedModelIsLooping(nodeID));
}

void WebModelPlayer::setIsLoopingAnimation(WebCore::NodeIdentifier nodeID, bool shouldLoop, CompletionHandler<void(bool success)>&& completion)
{
    setLoop(nodeID, shouldLoop);
    completion(shouldLoop);
}

void WebModelPlayer::animationDuration(WebCore::NodeIdentifier nodeID, CompletionHandler<void(std::optional<Seconds>&&)>&& completion)
{
    completion(Seconds(duration(nodeID)));
}

void WebModelPlayer::animationCurrentTime(WebCore::NodeIdentifier, CompletionHandler<void(std::optional<Seconds>&&)>&&)
{
}

void WebModelPlayer::setAnimationCurrentTime(WebCore::NodeIdentifier, Seconds, CompletionHandler<void(bool success)>&&)
{
}

RefPtr<WebCore::ImageBuffer> WebModelPlayer::snapshotCurrentFrame(const WebCore::FloatSize& deviceSize, const WebCore::ColorSpace& colorSpace)
{
    return snapshot(deviceSize, colorSpace);
}

void WebModelPlayer::handleMouseDown(const WebCore::LayoutPoint& startingPoint, MonotonicTime)
{
    mouseDown(startingPoint);
}

void WebModelPlayer::handleMouseMove(const WebCore::LayoutPoint& currentPoint, MonotonicTime)
{
    mouseMove(currentPoint);
}

void WebModelPlayer::handleMouseUp(const WebCore::LayoutPoint&, MonotonicTime)
{
    mouseUp();
}

void WebModelPlayer::configureGraphicsLayer(WebCore::GraphicsLayer& graphicsLayer, WebCore::ModelPlayerGraphicsLayerConfiguration&& configuration)
{
    m_graphicsLayer = graphicsLayer;
    graphicsLayer.setContentsDisplayDelegate(contentsDisplayDelegate(), WebCore::GraphicsLayer::ContentsLayerPurpose::Canvas);
}

void WebModelPlayer::adoptContentsDisplayDelegateFrom(WebCore::ModelPlayer& previousPlayer)
{
    auto* webPrevious = dynamicDowncast<WebModelPlayer>(previousPlayer);
    if (!webPrevious)
        return;

    RefPtr delegate = std::exchange(webPrevious->m_contentsDisplayDelegate, nullptr);
    if (!delegate)
        return;

    delegate->setModelPlayer(*this);
    m_contentsDisplayDelegate = WTF::move(delegate);
}

WebCore::GraphicsLayerContentsDisplayDelegate* WebModelPlayer::contentsDisplayDelegate()
{
    if (auto buffer = displayBuffer(); !m_contentsDisplayDelegate && buffer) {
        RefPtr modelDisplayDelegate = ModelDisplayBufferDisplayDelegate::create(*this);
        m_contentsDisplayDelegate = modelDisplayDelegate;
        modelDisplayDelegate->setDisplayBuffer(*buffer);
#if HAVE(SUPPORT_HDR_DISPLAY) && ENABLE(PIXEL_FORMAT_RGBA16F)
        if (m_dynamicRangeLimit == WebCore::PlatformDynamicRangeLimit::standard())
            modelDisplayDelegate->setContentsFormat(WebCore::ContentsFormat::RGBA8);
#endif
    }

    return m_contentsDisplayDelegate.get();
}

#if ENABLE(SPATIAL_PORTAL)
void WebModelPlayer::setAnchor(WebCore::NodeIdentifier nodeID, std::optional<WebCore::NodeIdentifier> anchorNode, const String& placement)
{
    setAnchorValue(nodeID, anchorNode, placement);
}

std::optional<WebModelPlayer::PortalLayerBacking> WebModelPlayer::portalLayerBacking(WebCore::GraphicsLayer* layer)
{
    RefPtr graphicsLayer = dynamicDowncast<GraphicsLayerCARemote>(layer);
    if (!graphicsLayer)
        return std::nullopt;

    RefPtr platformLayer = dynamicDowncast<PlatformCALayerRemote>(graphicsLayer->platformCALayerIgnoringStructuralLayer());
    if (!platformLayer)
        return std::nullopt;

    CheckedPtr backingStore = platformLayer->properties().backingStoreOrProperties.store.get();
    if (!backingStore || backingStore->type() != RemoteLayerBackingStore::Type::IOSurface)
        return std::nullopt;

    if (platformLayer->contentsFormat() != WebCore::ContentsFormat::RGBA8) {
        platformLayer->setContentsFormat(WebCore::ContentsFormat::RGBA8);
        platformLayer->setNeedsDisplay();
        return std::nullopt;
    }

    auto bufferSet = backingStore->bufferSetIdentifier();
    if (!bufferSet)
        return std::nullopt;

    return PortalLayerBacking { *bufferSet, backingStore->isOpaque() };
}

void WebModelPlayer::logAnchorChainCycle(WebCore::NodeIdentifier nodeID) const
{
    RELEASE_LOG_ERROR(ModelElement, "%p - WebModelPlayer::pushPortalChildTransform: refusing to anchor nodeID=%" PRIu64 " because its anchor chain leads back to it", this, nodeID.toUInt64());
}
#endif

#if HAVE(SUPPORT_HDR_DISPLAY) && ENABLE(PIXEL_FORMAT_RGBA16F)
static WebCore::ContentsFormat contentsFormatForDynamicRange(bool isStandard)
{
    return isStandard ? WebCore::ContentsFormat::RGBA8 : WebCore::ContentsFormat::RGBA16F;
}

void WebModelPlayer::updateScreenHeadroomFromPage()
{
    RefPtr page { m_page };
    if (!page)
        return;

    auto platformScreen = WebCore::PlatformScreen::singleton();
    if (auto data = platformScreen->screenData(page->displayID()))
        updateScreenHeadroom(data->currentEDRHeadroom, data->suppressEDR);
}

void WebModelPlayer::reloadForDynamicRange(Vector<PendingReload>&& pendingReloads)
{
    auto transformStates = pendingReloads.map([&](auto& pending) -> std::unique_ptr<WebCore::ModelPlayerTransformState> {
        auto transformState = currentTransformState(pending.nodeID);
        return transformState ? WTF::move(*transformState) : nullptr;
    });

    releaseModelResources();

    for (size_t index = 0; index < pendingReloads.size(); ++index) {
        auto& pending = pendingReloads[index];
        reload(pending.nodeID, pending.modelSource, m_lastLayoutSize, pending.animationState, WTF::move(transformStates[index]));
    }
}
#endif

void WebModelPlayer::scheduleUpdateIfNeeded()
{
    if (!m_isUpdateLoopRunning || m_isUpdateScheduled)
        return;

    RefPtr corePage { m_page };
    if (!corePage)
        return;

    RefPtr document = corePage->localTopDocument();
    if (!document)
        return;

    m_isUpdateScheduled = true;
    protect(document->eventLoop())->queueTask(WebCore::TaskSource::ModelElement, [protectedThis = protect(*this)] {
        protectedThis->m_isUpdateScheduled = false;
        protectedThis->update();
    });
}

void WebModelPlayer::renderModel(uint32_t textureIndex)
{
    protect(m_currentModel)->render(textureIndex, [protectedThis = protect(*this), textureIndex](bool result) mutable {
        ensureOnMainThread([protectedThis = WTF::move(protectedThis), result, textureIndex] {
            protectedThis->didRender(result, textureIndex);
        });
    });
}

void WebModelPlayer::presentDisplayBuffer()
{
    auto buffer = displayBuffer();
    if (!buffer || !contentsDisplayDelegate())
        return;
    Ref delegate = *m_contentsDisplayDelegate;
#if HAVE(SUPPORT_HDR_DISPLAY) && ENABLE(PIXEL_FORMAT_RGBA16F)
    delegate->setContentsFormat(contentsFormatForDynamicRange(m_usingStandardDynamicRange));
#endif
    delegate->setDisplayBuffer(*buffer);
#if HAVE(SUPPORT_HDR_DISPLAY) && ENABLE(PIXEL_FORMAT_RGBA16F)
    updateScreenHeadroomFromPage();
#endif
}

const MachSendRight* WebModelPlayer::displayBuffer() const
{
    if (m_displayTextureIndex >= m_displayBuffers.size())
        return nullptr;

    return &m_displayBuffers[m_displayTextureIndex];
}

static std::optional<WebCore::SharedMemoryHandle> loadData(RetainPtr<CFStringRef> filename)
{
    RetainPtr<NSBundle> myBundle = [NSBundle bundleWithIdentifier:@"com.apple.WebCore"];
    RetainPtr<NSURL> nsFileURL = [myBundle URLForResource:(__bridge NSString *)filename.get() withExtension:@""];
    RetainPtr<NSData> data = [NSData dataWithContentsOfURL:nsFileURL.get() options:0 error:nil];
    if (!data || ![data length])
        return std::nullopt;
    return WebCore::SharedMemoryHandle::createCopy(WTF::span(data.get()), WebCore::SharedMemoryProtection::ReadOnly);
}

RefPtr<Mesh> WebModelPlayer::createModelBacking(WebCore::GPU& gpu, bool standardDynamicRange)
{
    WEBMODEL_WEB_MODEL_PLAYER_DECLARE_DIFFUSE_AND_SPECULAR_TEXTURES
    Ref backing = gpu.backing();
    return downcast<RemoteGPUProxy>(backing).createModelBacking(m_currentPixelSize.width(), m_currentPixelSize.height(), WTF::move(diffuseTexture), WTF::move(specularTexture), standardDynamicRange, [protectedThis = protect(*this)](Vector<MachSendRight>&& surfaceHandles) {
        if (surfaceHandles.size()) {
            protectedThis->m_displayBuffers = WTF::move(surfaceHandles);
            protectedThis->resetForNewDisplayBuffers();
#if HAVE(SUPPORT_HDR_DISPLAY) && ENABLE(PIXEL_FORMAT_RGBA16F)
            protectedThis->updateScreenHeadroomFromPage();
#endif
        }
    });
}

void WebModelPlayer::resizeModel(Mesh& model, unsigned width, unsigned height)
{
    model.sizeDidChange(width, height, [protectedThis = protect(*this)](Vector<MachSendRight>&& newBuffers) {
        if (newBuffers.isEmpty())
            return;

        protectedThis->m_displayBuffers = WTF::move(newBuffers);
        protectedThis->resetForNewDisplayBuffers();
        if (protectedThis->m_contentsDisplayDelegate)
            protect(protectedThis->m_contentsDisplayDelegate)->setDisplayBuffer(*protectedThis->displayBuffer());
        protectedThis->startUpdateLoopIfNeeded();
    });
}

RefPtr<WebCore::ImageBuffer> WebModelPlayer::createSnapshotImageBuffer(const WebCore::FloatSize& deviceSize, const WebCore::ColorSpace& colorSpace)
{
    RefPtr corePage { m_page };
    if (!corePage)
        return nullptr;

    return WebCore::ImageBuffer::create(deviceSize, WebCore::RenderingMode::Accelerated, WebCore::RenderingPurpose::Snapshot, 1, colorSpace, WebCore::PixelFormat::BGRA8, &corePage->chrome());
}

bool WebModelPlayer::createOrbitSimulatorIfNeeded()
{
    if (m_orbitSimulator)
        return false;
    lazyInitialize(m_orbitSimulator, adoptNS([[WKStageModeOrbitSimulator alloc] init]));
    return true;
}

void WebModelPlayer::setPlaybackRate(WebCore::NodeIdentifier nodeID, double newRate, CompletionHandler<void(double effectivePlaybackRate)>&& completion)
{
    applyPlaybackRate(nodeID, newRate);
    completion(newRate);
}

void WebModelPlayer::setPaused(WebCore::NodeIdentifier nodeID, bool paused, CompletionHandler<void(bool succeeded)>&& completion)
{
    completion(applyPaused(nodeID, paused));
}

void WebModelPlayer::setCurrentTime(WebCore::NodeIdentifier nodeID, Seconds currentTime, CompletionHandler<void()>&& completion)
{
    applyCurrentTime(nodeID, currentTime);
    completion();
}

void WebModelPlayer::setEnvironmentMap(Ref<WebCore::SharedBuffer>&& data, const URL& sourceURL)
{
    m_environmentMapKind = WebCore::EnvironmentMapKind::Custom;
    m_environmentMapURL = sourceURL;
    m_environmentMap = WTF::move(data);
    m_environmentMapPushedToCurrentModel = false;
    pushEnvironmentMapToModel();
}

#if ENABLE(SPATIAL_PORTAL)
void WebModelPlayer::disableEnvironmentMap()
{
    if (m_environmentMapKind == WebCore::EnvironmentMapKind::None)
        return;

    m_environmentMapKind = WebCore::EnvironmentMapKind::None;
    m_environmentMapURL = { };
    m_environmentMap = std::nullopt;
    m_environmentMapPushedToCurrentModel = false;
    pushEnvironmentMapToModel();
}

void WebModelPlayer::enableSystemEnvironmentMap()
{
    if (m_environmentMapKind == WebCore::EnvironmentMapKind::Default)
        return;

    m_environmentMapKind = WebCore::EnvironmentMapKind::Default;
    m_environmentMapURL = { };
    m_environmentMap = std::nullopt;
    m_environmentMapPushedToCurrentModel = false;
    pushEnvironmentMapToModel();
}
#endif

bool WebModelPlayer::disableReloading()
{
    static bool disableReloading = [[NSUserDefaults standardUserDefaults] boolForKey:@"WebKitDisableModelPlayerReloading"];
    return disableReloading;
}

void WebModelPlayer::reload(WebCore::NodeIdentifier nodeID, WebCore::Model& modelSource, WebCore::LayoutSize size, WebCore::ModelPlayerAnimationState& animationState, std::unique_ptr<WebCore::ModelPlayerTransformState>&& transformState)
{
    if (disableReloading())
        return;

    restoreAnimationState(nodeID, animationState);

    loadHostedModel(nodeID, modelSource, size);

    if (transformState) {
        setStageMode(transformState->stageMode());
        if (auto entityTransform = transformState->entityTransform())
            setEntityTransform(nodeID, *entityTransform);
    }
}

std::optional<std::unique_ptr<WebCore::ModelPlayerTransformState>> WebModelPlayer::currentTransformState(WebCore::NodeIdentifier nodeID) const
{
    if (!hostedModelIsLooping(nodeID) || !m_currentModel)
        return std::nullopt;

    std::optional<WebCore::TransformationMatrix> transform = entityTransform(nodeID);

    auto [center, extents] = boundingBoxCenterAndExtents(nodeID);

    return ModelProcessModelPlayerTransformState::create(transform, center, extents, false, m_stageMode);
}

}

#endif
