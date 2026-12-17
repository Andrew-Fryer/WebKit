// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation
// Copyright (C) 2021-2023 Apple Inc. All rights reserved.
// Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
// Copyright (C) 2026 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_GPU_PROCESS_MODEL && ENABLE_GPU_PROCESS_WEBGPU_SWIFT

internal import CxxStdlib
internal import Foundation
internal import Metal
internal import WebKit_Internal
internal import WebCore_Private
internal import simd
internal import wtf

// A model one node of the player hosts, and its loader.
@MainActor
final class WebModelPlayerHostedModel {
    enum PauseState {
        case none
        case playing
        case paused
    }

    var loader: WKBridgeModelLoader?
    var retainedData: Foundation.Data?
    var meshIDs = WebKit.WebModelPlayer.ResourceIDMap()
    var materialIDs = WebKit.WebModelPlayer.ResourceIDMap()
    var textureIDs = WebKit.WebModelPlayer.ResourceIDMap()
    var didFinishLoading = false
    var pendingClientFinishLoadingNotification = false
    var autoplay = false
    var pauseState = PauseState.none
    var playbackRate = 1.0
    var isLooping = false
    var animationStateToRestore: WebCore.ModelPlayerAnimationState?
    #if HAVE_SUPPORT_HDR_DISPLAY && ENABLE_PIXEL_FORMAT_RGBA16F
    var cachedModelSource: WebCore.Model?
    #endif
    #if ENABLE_SPATIAL_PORTAL
    var childTransform: WebCore.TransformationMatrix?
    var anchorNode: WebCore.NodeIdentifier?
    var anchorPlacementName = WTF.String()
    var anchorCorrection: WebCore.TransformationMatrix?
    #endif

    var isPlaying: Bool { pauseState == .playing }
}

// The Swift state of a WebModelPlayer, from its constructor to its destructor.
@MainActor
final class WebModelPlayerState {
    var hostedModels: [UInt64: WebModelPlayerHostedModel] = [:]

    func hostedModel(_ nodeID: WebCore.NodeIdentifier) -> WebModelPlayerHostedModel? {
        hostedModels[nodeID.toUInt64()]
    }

    // FIXME: Keep this state in WebModelPlayer when a C++ member can hold a Swift object without an unsafe Unmanaged pointer.
    // createState and destroyState are the only places that add and remove an entry.
    static var byPlayer: [UInt64: WebModelPlayerState] = [:]
}

extension WebKit.WebModelPlayer {
    @MainActor
    private var state: WebModelPlayerState {
        guard let state = WebModelPlayerState.byPlayer[m_id.toUInt64()] else {
            preconditionFailure("The player has no Swift state")
        }
        return state
    }

    // MARK: Hosted model state

    @cxx
    @implementation
    @MainActor
    func createState() {
        WebModelPlayerState.byPlayer[m_id.toUInt64()] = WebModelPlayerState()
    }

    @cxx
    @implementation
    @MainActor
    func destroyState() {
        // The order of the key set is the order the hosted models are destroyed in.
        for nodeID in Array(m_hostedModelKeys) {
            state.hostedModels[nodeID.toUInt64()] = nil
        }
        WebModelPlayerState.byPlayer[m_id.toUInt64()] = nil
    }

    // Creates the hosted model on first use and records its key.
    @MainActor
    private func ensureHostedModel(_ nodeID: WebCore.NodeIdentifier) -> WebModelPlayerHostedModel {
        if let hosted = state.hostedModel(nodeID) {
            return hosted
        }
        let hosted = WebModelPlayerHostedModel()
        state.hostedModels[nodeID.toUInt64()] = hosted
        addHostedModelKey(nodeID)
        return hosted
    }

    @cxx
    @implementation
    @MainActor
    func hostedModelIsLooping(_ nodeID: WebCore.NodeIdentifier) -> WebKit.WebModelPlayer.OptionalBool {
        guard let hosted = state.hostedModel(nodeID) else {
            return .init()
        }
        return .init(hosted.isLooping)
    }

    // MARK: Playback

    @cxx
    @implementation
    @MainActor
    func applyPlaybackRate(_ nodeID: WebCore.NodeIdentifier, _ newRate: Double) {
        let hosted = ensureHostedModel(nodeID)
        hosted.playbackRate = newRate
        if let animationStateToRestore = hosted.animationStateToRestore,
            Optional(fromCxx: animationStateToRestore.effectivePlaybackRate()) != newRate
        {
            hosted.animationStateToRestore?.setCurrentTime(animationStateToRestore.currentTime(), WTF.MonotonicTime.now())
            hosted.animationStateToRestore?.setPlaybackRate(newRate)
        }
        startUpdateLoopIfNeeded()
    }

    @cxx
    @implementation
    @MainActor
    func applyPaused(_ nodeID: WebCore.NodeIdentifier, _ paused: Bool) -> Bool {
        guard let hosted = state.hostedModel(nodeID) else {
            return false
        }
        if let animationStateToRestore = hosted.animationStateToRestore {
            if animationStateToRestore.paused() != paused {
                hosted.animationStateToRestore?.setCurrentTime(animationStateToRestore.currentTime(), WTF.MonotonicTime.now())
                hosted.animationStateToRestore?.setPaused(paused)
            }
        } else {
            play(nodeID, !paused)
        }
        return !self.isPlaceholder() && (paused || self.duration(nodeID) > 0)
    }

    @cxx
    @implementation
    @MainActor
    func applyCurrentTime(_ nodeID: WebCore.NodeIdentifier, _ currentTime: WTF.Seconds) {
        let seconds = clamped(currentTime.seconds(), 0, self.duration(nodeID))
        if let hosted = state.hostedModel(nodeID) {
            if hosted.animationStateToRestore != nil {
                hosted.animationStateToRestore?.setCurrentTime(WTF.Seconds(seconds), WTF.MonotonicTime.now())
            } else {
                hosted.loader?.setCurrentTime(seconds)
                #if ENABLE_SPATIAL_PORTAL
                pushAnchoredPortalChildTransforms(nodeID)
                #endif
            }
        }
        startUpdateLoopIfNeeded()
    }

    @cxx
    @implementation
    @MainActor
    func restoreAnimationState(_ nodeID: WebCore.NodeIdentifier, _ animationState: WebCore.ModelPlayerAnimationState) {
        let hosted = ensureHostedModel(nodeID)
        hosted.autoplay = animationState.autoplay()
        hosted.isLooping = animationState.loop()
        if let playbackRate = Optional(fromCxx: animationState.effectivePlaybackRate()) {
            hosted.playbackRate = playbackRate
        }
        hosted.animationStateToRestore = animationState
    }

    @cxx
    @implementation
    @MainActor
    public override func identifier() -> WebCore.ModelPlayerIdentifier {
        m_id
    }

    @cxx
    @implementation
    @MainActor
    override func duration(_ nodeID: WebCore.NodeIdentifier) -> Double {
        guard let hosted = state.hostedModel(nodeID) else {
            return 0
        }
        if let animationStateToRestore = hosted.animationStateToRestore {
            return animationStateToRestore.duration().seconds()
        }
        guard let loader = hosted.loader else {
            return 0
        }
        return loader.duration()
    }

    @cxx
    @implementation
    @MainActor
    override func paused(_ nodeID: WebCore.NodeIdentifier) -> Bool {
        guard let hosted = state.hostedModel(nodeID) else {
            return true
        }
        if let animationStateToRestore = hosted.animationStateToRestore {
            return animationStateToRestore.paused()
        }
        return !hosted.isPlaying
    }

    @cxx
    @implementation
    @MainActor
    override func currentTime(_ nodeID: WebCore.NodeIdentifier) -> WTF.Seconds {
        guard let hosted = state.hostedModel(nodeID) else {
            return WTF.Seconds(0)
        }
        if let animationStateToRestore = hosted.animationStateToRestore {
            return animationStateToRestore.currentTime()
        }
        guard let loader = hosted.loader else {
            return WTF.Seconds(0)
        }
        return WTF.Seconds(loader.currentTime())
    }

    @cxx
    @implementation
    @MainActor
    override func setAutoplay(_ nodeID: WebCore.NodeIdentifier, _ autoplay: Bool) {
        let hosted = ensureHostedModel(nodeID)
        hosted.autoplay = autoplay
        hosted.animationStateToRestore?.setAutoplay(autoplay)
    }

    @cxx
    @implementation
    @MainActor
    override func setLoop(_ nodeID: WebCore.NodeIdentifier, _ loop: Bool) {
        let hosted = ensureHostedModel(nodeID)
        if hosted.isLooping == loop {
            return
        }
        hosted.isLooping = loop
        hosted.animationStateToRestore?.setLoop(loop)
        hosted.loader?.setLoop(loop)
        startUpdateLoopIfNeeded()
    }

    @MainActor
    private func play(_ nodeID: WebCore.NodeIdentifier, _ playing: Bool) {
        guard let hosted = state.hostedModel(nodeID) else {
            return
        }
        playHosted(nodeID, hosted, playing)
    }

    @MainActor
    private func playHosted(_ nodeID: WebCore.NodeIdentifier, _ hosted: WebModelPlayerHostedModel, _ playing: Bool) {
        guard m_currentModel.get() != nil else {
            return
        }
        if playing && !hosted.isLooping && self.currentTime(nodeID).seconds() >= self.duration(nodeID) {
            hosted.loader?.setCurrentTime(0)
        }
        hosted.pauseState = playing ? .playing : .paused
        updateMeshPlayState()
        if playing {
            startUpdateLoopIfNeeded()
        }
    }

    @MainActor
    private func updateMeshPlayState() {
        guard let model = m_currentModel.get() else {
            return
        }
        model.play(state.hostedModels.values.contains { $0.isPlaying })
    }

    // MARK: Loading

    @MainActor
    private func hasAnyLoadedChild() -> Bool {
        state.hostedModels.values.contains { $0.didFinishLoading }
    }

    @MainActor
    private func removeHostedModelResources(_ nodeID: WebCore.NodeIdentifier, _ hosted: WebModelPlayerHostedModel) {
        let meshIDs = hosted.meshIDs.take()
        let materialIDs = hosted.materialIDs.take()
        let textureIDs = hosted.textureIDs.take()
        if let model = m_currentModel.get() {
            if !meshIDs.isEmpty() || !materialIDs.isEmpty() || !textureIDs.isEmpty() {
                let ignoresResult: WTF.BoolCompletionHandler = .init(isolation: nil) { _ in }
                model.processRemovals(
                    consuming: meshIDs,
                    consuming: materialIDs,
                    consuming: textureIDs,
                    consuming: ignoresResult
                )
            }
            model.removeModel(nodeID)
        }
        hosted.loader = nil
        hosted.retainedData = nil
    }

    @cxx
    @implementation
    @MainActor
    override func unload(_ nodeID: WebCore.NodeIdentifier) {
        guard let hosted = state.hostedModels.removeValue(forKey: nodeID.toUInt64()) else {
            return
        }
        withProtectedSelf(self) {
            m_hostedModelKeys.remove(nodeID)
            removeHostedModelResources(nodeID, hosted)
            if state.hostedModels.isEmpty && !hasPromotedDOMContent() {
                releaseModelResources()
                return
            }
            #if ENABLE_SPATIAL_PORTAL
            pushAnchoredPortalChildTransforms(nodeID)
            #endif
            notifyEntityTransformUpdated()
            startUpdateLoopIfNeeded()
        }
    }

    @cxx
    @implementation
    @MainActor
    public func releaseModelResources() {
        m_currentModel = .init()
        for nodeID in Array(m_hostedModelKeys) {
            guard let hosted = state.hostedModel(nodeID) else {
                continue
            }
            hosted.loader = nil
            hosted.retainedData = nil
            hosted.didFinishLoading = false
            hosted.pendingClientFinishLoadingNotification = false
            hosted.meshIDs = .init()
            hosted.materialIDs = .init()
            hosted.textureIDs = .init()
        }
        m_displayBuffers.clear()
        m_environmentMapPushedToCurrentModel = false
        m_isUpdateLoopRunning = false
        m_isUpdateScheduled = false
        m_isUpdating = false
        m_displayTextureIndex = 0
        m_hasRenderedFrame = false
        #if ENABLE_SPATIAL_PORTAL
        let noPortalChildren = WebKit.WebModelPlayer.NodeIdentifierVector()
        setDisplayedPortalChildren(noPortalChildren)
        #endif
    }

    @cxx
    @implementation
    @MainActor
    override func load(_ nodeID: WebCore.NodeIdentifier, _ modelSource: WebCore.Model, _ size: WebCore.LayoutSize, _ unused: Bool) {
        state.hostedModel(nodeID)?.animationStateToRestore = nil
        loadHostedModel(nodeID, modelSource, size)
    }

    @cxx
    @implementation
    @MainActor
    func loadHostedModel(_ nodeID: WebCore.NodeIdentifier, _ modelSource: WebCore.Model, _ size: WebCore.LayoutSize) {
        withProtectedSelf(self) {
            guard ensureModelBacking(size) else {
                return
            }
            let hosted = ensureHostedModel(nodeID)
            removeHostedModelResources(nodeID, hosted)
            hosted.didFinishLoading = false
            hosted.pendingClientFinishLoadingNotification = false
            hosted.pauseState = .none

            #if HAVE_SUPPORT_HDR_DISPLAY && ENABLE_PIXEL_FORMAT_RGBA16F
            hosted.cachedModelSource = modelSource
            #endif

            let loader = WKBridgeModelLoader(gpuFamily: MTLGPUFamily.apple7)
            hosted.loader = loader
            setLoaderCallbacks(nodeID, loader)

            #if ENABLE_SPATIAL_PORTAL
            if hosted.childTransform != nil || hosted.anchorNode != nil {
                pushPortalChildTransform(nodeID)
            }
            #endif

            let data = modelSource.data().ptr().createNSData().get() as Foundation.Data? ?? Foundation.Data()
            hosted.retainedData = data
            let mimeType = WebKit.WebModelPlayer.modelMIMEType(modelSource).createNSString().get() as Swift.String? ?? ""
            if loader.loadModel(data, mimeType: mimeType) {
                #if ENABLE_SPATIAL_PORTAL
                for dependent in state.hostedModels.values where dependent.anchorNode?.toUInt64() == nodeID.toUInt64() {
                    dependent.anchorCorrection = nil
                }
                pushAnchoredPortalChildTransforms(nodeID)
                #endif
                startUpdateLoopIfNeeded()
            } else if let client = m_client.get() {
                client.didFailLoading(self, nodeID, WebCore.ResourceError())
            }
        }
    }

    // The loader's callbacks reach the player through a weak pointer and look the hosted model up again on every
    // call; each runs its task only while the hosted model still has this loader.
    @MainActor
    private func setLoaderCallbacks(_ nodeID: WebCore.NodeIdentifier, _ loader: WKBridgeModelLoader) {
        let weakPlayer = self.weakPlayer()
        let dispatch:
            @MainActor (
                WKBridgeModelLoader?, [AnyObject], (WebKit.WebModelPlayer, WebModelPlayerHostedModel) -> Void
            ) -> Void = { loader, request, task in
                guard let player = weakPlayer.get().get(), let loader else {
                    return
                }
                if let hosted = player.state.hostedModel(nodeID), hosted.loader === loader {
                    task(player, hosted)
                }
                loader.requestCompleted(request)
                player.startUpdateLoopIfNeeded()
            }
        loader.setCallbacks(
            modelUpdated: { [weak loader] updateRequest in
                dispatch(loader, updateRequest) { player, hosted in
                    player.modelDidUpdate(nodeID, hosted, updateRequest)
                }
            },
            textureUpdated: { [weak loader] updateTexture in
                dispatch(loader, updateTexture) { player, hosted in
                    guard let model = player.m_currentModel.get() else {
                        return
                    }
                    let descriptors = makeUpdateTextureDescriptors(updateTexture)
                    hosted.textureIDs.track(resourceIdentifiers(descriptors.size()) { descriptors[$0].identifier })
                    model.updateTexture(consuming: descriptors)
                }
            },
            materialUpdated: { [weak loader] updateMaterial in
                dispatch(loader, updateMaterial) { player, hosted in
                    guard let model = player.m_currentModel.get() else {
                        return
                    }
                    let descriptors = makeUpdateMaterialDescriptors(updateMaterial)
                    hosted.materialIDs.track(resourceIdentifiers(descriptors.size()) { descriptors[$0].identifier })
                    model.updateMaterial(consuming: descriptors)
                }
            },
            processRemovals: { [weak loader] removals in
                dispatch(loader, [removals]) { player, hosted in
                    let meshRemovals = makeTypedResourceIds(removals.meshRemovals)
                    let materialRemovals = makeTypedResourceIds(removals.materialRemovals)
                    let textureRemovals = makeTypedResourceIds(removals.textureRemovals)
                    hosted.meshIDs.forget(meshRemovals)
                    hosted.materialIDs.forget(materialRemovals)
                    hosted.textureIDs.forget(textureRemovals)
                    if let model = player.m_currentModel.get() {
                        let ignoresResult: WTF.BoolCompletionHandler = .init(isolation: nil) { _ in }
                        model.processRemovals(
                            consuming: meshRemovals,
                            consuming: materialRemovals,
                            consuming: textureRemovals,
                            consuming: ignoresResult
                        )
                    }
                }
            }
        )
    }

    @MainActor
    private func modelDidUpdate(
        _ nodeID: WebCore.NodeIdentifier,
        _ hosted: WebModelPlayerHostedModel,
        _ updateRequest: [WKBridgeUpdateMesh]
    ) {
        guard let model = m_currentModel.get() else {
            return
        }
        let descriptors = makeUpdateMeshDescriptors(updateRequest)
        hosted.meshIDs.track(resourceIdentifiers(descriptors.size()) { descriptors[$0].identifier })
        model.updateModel(nodeID, consume descriptors)
        if m_client.get() != nil && !hosted.didFinishLoading {
            hosted.didFinishLoading = true
            hosted.loader?.setLoop(hosted.isLooping)
            if let animationStateToRestore = hosted.animationStateToRestore.take() {
                playHosted(nodeID, hosted, !animationStateToRestore.paused())
                if let loader = hosted.loader {
                    loader.setCurrentTime(clamped(animationStateToRestore.currentTime().seconds(), 0, loader.duration()))
                }
                #if ENABLE_SPATIAL_PORTAL
                pushAnchoredPortalChildTransforms(nodeID)
                #endif
            } else if hosted.autoplay && hosted.pauseState == .none {
                playHosted(nodeID, hosted, true)
            }
            hosted.pendingClientFinishLoadingNotification = true
        }
        self.setStageMode(m_stageMode)
    }

    // MARK: Update loop and rendering

    @cxx
    @implementation
    @MainActor
    func startUpdateLoopIfNeeded() {
        if m_isUpdateLoopRunning {
            return
        }
        m_isUpdateLoopRunning = true
        scheduleUpdateIfNeeded()
    }

    @cxx
    @implementation
    @MainActor
    func update() {
        if state.hostedModels.isEmpty && !hasPromotedDOMContent() {
            return
        }
        if !m_isUpdateLoopRunning || m_isUpdating {
            return
        }
        m_isUpdating = true

        let now = WTF.MonotonicTime.now()
        let last = m_lastUpdateTime.secondsSinceEpoch().seconds()
        let elapsed: Float = last != 0 ? Float(now.secondsSinceEpoch().seconds() - last) : 1 / 60
        let elapsedTime = clamped(elapsed, 1 / 120, 1 / 15)
        m_lastUpdateTime = now

        let stageModeActive = simulate(elapsedTime)
        var everyChildIsAtRest = true
        var didReachEnd = false

        for nodeID in Array(m_hostedModelKeys) {
            guard let hosted = state.hostedModel(nodeID), let loader = hosted.loader else {
                continue
            }
            let wasPlaying = hosted.isPlaying
            let timeDelta: Float = wasPlaying ? Float(hosted.playbackRate) * elapsedTime : 0

            loader.update(Double(timeDelta))

            guard let hosted = state.hostedModel(nodeID) else {
                continue
            }
            #if ENABLE_SPATIAL_PORTAL
            if wasPlaying {
                pushAnchoredPortalChildTransforms(nodeID)
            }
            #endif
            if wasPlaying && hosted.didFinishLoading && !hosted.isLooping {
                let currentTime = loader.currentTime()
                let reachedEnd = hosted.playbackRate < 0 ? currentTime <= 0 : currentTime >= loader.duration()
                if reachedEnd {
                    hosted.pauseState = .paused
                    didReachEnd = true
                }
            }
            if hosted.isPlaying {
                everyChildIsAtRest = false
            }
        }

        if didReachEnd {
            updateMeshPlayState()
        }

        #if ENABLE_SPATIAL_PORTAL
        if m_portalPromotedChildrenNeedResolution {
            resolvePortalPromotedChildren()
        }
        var promotedChildrenAreAnimating = false
        if hasPromotedDOMContent() {
            if let client = m_client.get() {
                promotedChildrenAreAnimating = client.willRenderPortalFrame(self)
            }
        }
        #endif

        if !render() {
            m_isUpdating = false
        }

        #if ENABLE_SPATIAL_PORTAL
        if m_portalContentBufferFrames != 0 {
            m_portalContentBufferFrames -= 1
        }
        if everyChildIsAtRest && !stageModeActive && m_portalContentBufferFrames == 0
            && !m_portalPromotedChildrenNeedResolution && !promotedChildrenAreAnimating
        {
            m_isUpdateLoopRunning = false
        }
        #else
        if everyChildIsAtRest && !stageModeActive {
            m_isUpdateLoopRunning = false
        }
        #endif
        if m_needsEntityTransformNotification {
            notifyEntityTransformUpdated()
        }
    }

    @MainActor
    private func render() -> Bool {
        if !hasAnyLoadedChild() && !hasPromotedDOMContent() {
            return false
        }
        guard m_currentModel.get() != nil else {
            return false
        }
        let textureIndex = m_renderTextureIndex
        // The next line keeps the index below the buffer count, so the increment cannot overflow.
        m_renderTextureIndex &+= 1
        if Int(m_renderTextureIndex) >= m_displayBuffers.size() {
            m_renderTextureIndex = 0
        }
        #if ENABLE_SPATIAL_PORTAL
        m_inFlightPortalChildren.clear()
        for index in 0..<m_portalChildQuads.size() {
            let rootNodeID = m_portalChildQuads[index].rootNodeID
            if !m_inFlightPortalChildren.contains(rootNodeID) {
                m_inFlightPortalChildren.append(consuming: rootNodeID)
            }
        }
        #endif
        renderModel(textureIndex)
        return true
    }

    @cxx
    @implementation
    @MainActor
    func didRender(_ result: Bool, _ textureIndex: UInt32) {
        m_isUpdating = false
        if !result {
            #if ENABLE_SPATIAL_PORTAL
            retryRenderForPortalContent()
            #endif
            return
        }
        #if ENABLE_SPATIAL_PORTAL
        m_portalRenderRetries = 0
        let isFirstFrame = !m_hasRenderedFrame
        #endif
        m_displayTextureIndex = textureIndex
        m_hasRenderedFrame = true
        presentDisplayBuffer()
        notifyClientDidFinishLoading()
        scheduleDisplayUpdate()
        #if ENABLE_SPATIAL_PORTAL
        setDisplayedPortalChildren(exchange(&m_inFlightPortalChildren, with: .init()))
        if isFirstFrame && hasPromotedDOMContent() {
            if let client = m_client.get() {
                client.didUpdate(self)
            }
        }
        #endif
    }

    @MainActor
    private func scheduleDisplayUpdate() {
        m_graphicsLayer.get()?.setContentsNeedsDisplay()
    }

    // MARK: Stage mode, scene and accessibility

    @cxx
    @implementation
    @MainActor
    public override func isPlaceholder() -> Bool {
        m_currentModel.get() == nil
    }

    @cxx
    @implementation
    @MainActor
    override func setStageMode(_ stageMode: WebCore.StageModeOperation) {
        m_stageMode = stageMode
        if let model = m_currentModel.get() {
            withProtectedSelf(self) {
                model.setStageMode(effectiveStageMode())
                notifyEntityTransformUpdated()
                startUpdateLoopIfNeeded()
            }
        }
    }

    @MainActor
    private func effectiveStageMode() -> WebCore.StageModeOperation {
        #if ENABLE_SPATIAL_PORTAL
        if m_portalAction == .Orbit {
            return .Orbit
        }
        #endif
        return m_stageMode
    }

    @cxx
    @implementation
    @MainActor
    override func supportsTransform(_ transform: WebCore.TransformationMatrix) -> Bool {
        if m_stageMode != .None {
            return false
        }
        return WebKit.RemoteMeshProxy.supportsTransform(transform)
    }

    @cxx
    @implementation
    @MainActor
    override func supportsMouseInteraction() -> Bool {
        true
    }

    @cxx
    @implementation
    @MainActor
    override func accessibilityChildren() -> WebCore.ModelPlayerAccessibilityChildren {
        .init()
    }

    @cxx
    @implementation
    @MainActor
    override func enterFullscreen() {
    }

    @cxx
    @implementation
    @MainActor
    override func environmentMapForTesting() -> WTF.String {
        switch m_environmentMapKind {
        case .None:
            return WTF.String("none")
        case .Default:
            return WTF.String("auto")
        case .Custom:
            return environmentMapURLString()
        @unknown default:
            preconditionFailure("Not reached")
        }
    }

    // MARK: Model backing and display buffers

    @MainActor
    private func ensureModelBacking(_ size: WebCore.LayoutSize) -> Bool {
        if m_currentModel.get() != nil {
            return true
        }
        guard let corePage = m_page.get() else {
            return false
        }
        m_renderTextureIndex = 0
        m_displayTextureIndex = 0
        m_hasRenderedFrame = false
        m_isUpdateLoopRunning = false
        guard let document = corePage.localTopDocument() else {
            return false
        }
        guard let window = document.window() else {
            return false
        }
        guard let gpu = window.navigator().gpu() else {
            return false
        }

        let cssSize = size
        m_currentPixelSize = pixelSize(size, document.deviceScaleFactor())

        #if HAVE_SUPPORT_HDR_DISPLAY && ENABLE_PIXEL_FORMAT_RGBA16F
        m_lastLayoutSize = cssSize
        let standardDynamicRange = m_dynamicRangeLimit.value() == WebCore.PlatformDynamicRangeLimit.standard().value()
        m_usingStandardDynamicRange = standardDynamicRange
        m_lastSentContentsHeadroom = -1
        #else
        let standardDynamicRange = false
        #endif

        m_currentModel = createModelBacking(gpu, standardDynamicRange)
        guard let model = m_currentModel.get() else {
            return false
        }
        model.setViewportSize(cssSize.width().toFloat(), cssSize.height().toFloat())

        #if ENABLE_SPATIAL_PORTAL
        if let portalTransform = Optional(fromCxx: m_portalTransform) {
            model.setPortalTransform(portalTransform)
            if !m_portalChildQuads.isEmpty() {
                model.setPortalChildQuads(consuming: m_portalChildQuads)
            }
        }
        #endif

        m_environmentMapPushedToCurrentModel = false
        pushEnvironmentMapToModel()
        return true
    }

    @cxx
    @implementation
    @MainActor
    func resetForNewDisplayBuffers() {
        m_renderTextureIndex = 0
        m_displayTextureIndex = 0
        m_hasRenderedFrame = false
        #if ENABLE_SPATIAL_PORTAL
        let noPortalChildren = WebKit.WebModelPlayer.NodeIdentifierVector()
        setDisplayedPortalChildren(noPortalChildren)
        #endif
    }

    @cxx
    @implementation
    @MainActor
    override func sizeDidChange(_ size: WebCore.LayoutSize) {
        withProtectedSelf(self) {
            #if ENABLE_SPATIAL_PORTAL
            if isSpatialPortal() {
                m_portalLayoutSize = .init(size)
                if m_currentModel.get() == nil {
                    _ = ensurePortalContentBacking()
                    return
                }
            }
            #endif

            guard let currentModel = m_currentModel.get() else {
                return
            }
            guard let corePage = m_page.get(), let document = corePage.localTopDocument() else {
                return
            }

            let newPixelSize = pixelSize(size, document.deviceScaleFactor())
            if newPixelSize.width() == m_currentPixelSize.width() && newPixelSize.height() == m_currentPixelSize.height() {
                return
            }
            m_currentPixelSize = newPixelSize
            #if HAVE_SUPPORT_HDR_DISPLAY && ENABLE_PIXEL_FORMAT_RGBA16F
            m_lastLayoutSize = size
            #endif

            resizeModel(currentModel, UInt32(bitPattern: newPixelSize.width()), UInt32(bitPattern: newPixelSize.height()))

            if let model = m_currentModel.get() {
                model.setViewportSize(size.width().toFloat(), size.height().toFloat())
            }
            notifyEntityTransformUpdated()
        }
    }

    // MARK: Snapshots and mouse input

    private static let defaultDragToRotationMultiplier: Float = 0.005
    private static let dragToRotationMultiplier = defaultDragToRotationMultiplier * dragToRotationFactor()

    @cxx
    @implementation
    @MainActor
    func snapshot(_ deviceSize: WebCore.FloatSize, _ colorSpace: WebCore.ColorSpace) -> WebKit.WebModelPlayer.RefPtrImageBuffer {
        guard let currentModel = m_currentModel.get(), m_hasRenderedFrame,
            Int(m_displayTextureIndex) < m_displayBuffers.size()
        else {
            return .init()
        }
        let buffer = createSnapshotImageBuffer(deviceSize, colorSpace)
        guard let imageBuffer = buffer.get() else {
            return .init()
        }
        imageBuffer.flushDrawingContext()
        currentModel.paintCurrentFrameToImageBuffer(imageBuffer.renderingResourceIdentifier(), m_displayTextureIndex)
        return buffer
    }

    @cxx
    @implementation
    @MainActor
    func mouseDown(_ startingPoint: WebCore.LayoutPoint) {
        m_initialPoint = .init(startingPoint)
        if createOrbitSimulatorIfNeeded() {
            // Seed from the current pose so a gesture after reload doesn't snap to default.
            if let model = m_currentModel.get(), let transform = Optional(fromCxx: model.entityTransform()) {
                let matrix = transform.v
                let c0 = simd_normalize(SIMD3<Float>(matrix.columns.0.x, matrix.columns.0.y, matrix.columns.0.z))
                let c1 = simd_normalize(SIMD3<Float>(matrix.columns.1.x, matrix.columns.1.y, matrix.columns.1.z))
                let c2 = simd_normalize(SIMD3<Float>(matrix.columns.2.x, matrix.columns.2.y, matrix.columns.2.z))
                m_orbitSimulator.get()?.setCurrentYaw(atan2(-c2.x, c0.x), pitch: atan2(-c1.z, c1.y))
            }
        }
        m_orbitSimulator.get()?.gestureDidBegin()
        startUpdateLoopIfNeeded()
    }

    @cxx
    @implementation
    @MainActor
    func mouseMove(_ currentPoint: WebCore.LayoutPoint) {
        guard let initialPoint = Optional(fromCxx: m_initialPoint) else {
            return
        }
        let totalDeltaX = layoutUnitDifference(initialPoint.x(), currentPoint.x()) * Self.dragToRotationMultiplier
        let totalDeltaY = layoutUnitDifference(currentPoint.y(), initialPoint.y()) * Self.dragToRotationMultiplier
        guard let orbitSimulator = m_orbitSimulator.get() else {
            return
        }
        orbitSimulator.gestureDidUpdate(withDeltaX: totalDeltaX, deltaY: totalDeltaY)
        startUpdateLoopIfNeeded()
    }

    @cxx
    @implementation
    @MainActor
    func mouseUp() {
        m_initialPoint = .init()
        if let orbitSimulator = m_orbitSimulator.get() {
            orbitSimulator.gestureDidEnd()
            startUpdateLoopIfNeeded()
        }
    }

    @MainActor
    private func simulate(_ elapsedTime: Float) -> Bool {
        guard let model = m_currentModel.get() else {
            return false
        }
        guard let orbitSimulator = m_orbitSimulator.get() else {
            return false
        }
        let isGestureActive = Optional(fromCxx: m_initialPoint) != nil
        let inertiaActive = orbitSimulator.step(withElapsedTime: elapsedTime)
        if isGestureActive || inertiaActive {
            let yaw = orbitSimulator.currentYaw
            let pitch = orbitSimulator.currentPitch
            let roll: Float = 0
            model.setRotation(yaw, pitch, roll)
            m_needsEntityTransformNotification = true
            return true
        }
        return false
    }

    // MARK: Entity transform and animation state

    @cxx
    @implementation
    @MainActor
    override func setEntityTransform(_ nodeID: WebCore.NodeIdentifier, _ transform: WebCore.TransformationMatrix) {
        #if ENABLE_SPATIAL_PORTAL
        if isSpatialPortal() {
            ensureHostedModel(nodeID).childTransform = transform
            if m_currentModel.get() != nil {
                pushPortalChildTransform(nodeID)
                pushAnchoredPortalChildTransforms(nodeID)
                startUpdateLoopIfNeeded()
            }
            return
        }
        #endif

        if let model = m_currentModel.get() {
            withProtectedSelf(self) {
                model.setEntityTransform(WebModel.Float4x4(WebKit.RemoteMeshProxy.matrixOf(transform)))
                notifyEntityTransformUpdated()
                startUpdateLoopIfNeeded()
            }
        }
    }

    @cxx
    @implementation
    @MainActor
    override func entityTransform(_ nodeID: WebCore.NodeIdentifier) -> WebKit.WebModelPlayer.OptionalTransformationMatrix {
        #if ENABLE_SPATIAL_PORTAL
        if isSpatialPortal() {
            return portalChildTransform(nodeID)
        }
        #endif
        if let model = m_currentModel.get(), let transform = Optional(fromCxx: model.entityTransform()) {
            return .init(WebCore.TransformationMatrix(transform.v))
        }
        return .init()
    }

    @cxx
    @implementation
    @MainActor
    override func currentAnimationState(_ nodeID: WebCore.NodeIdentifier) -> WebKit.WebModelPlayer.OptionalModelPlayerAnimationState {
        guard let hosted = state.hostedModel(nodeID) else {
            return .init()
        }
        if let animationStateToRestore = hosted.animationStateToRestore {
            return .init(animationStateToRestore)
        }
        if m_currentModel.get() == nil {
            return .init()
        }
        let paused = !hosted.isPlaying
        let animationDuration = WTF.Seconds(self.duration(nodeID))
        let effectivePlaybackRate = hosted.playbackRate
        let lastCachedCurrentTime = self.currentTime(nodeID)
        let lastCachedClockTimestamp = WTF.MonotonicTime.now()
        return .init(
            WebCore.ModelPlayerAnimationState(
                hosted.autoplay,
                hosted.isLooping,
                paused,
                animationDuration,
                .init(effectivePlaybackRate),
                .init(lastCachedCurrentTime),
                .init(lastCachedClockTimestamp)
            )
        )
    }

    @cxx
    @implementation
    @MainActor
    func boundingBoxCenterAndExtents(_ nodeID: WebCore.NodeIdentifier) -> WebKit.WebModelPlayer.CenterAndExtents {
        guard let model = m_currentModel.get(), let bounds = Optional(fromCxx: model.centerAndExtents(nodeID)) else {
            return .init(first: WebCore.FloatPoint3D(), second: WebCore.FloatPoint3D())
        }
        let center = bounds.first
        let extents = bounds.second
        return .init(
            first: WebCore.FloatPoint3D(center.x, center.y, center.z),
            second: WebCore.FloatPoint3D(extents.x, extents.y, extents.z)
        )
    }

    // MARK: Dynamic range

    #if HAVE_SUPPORT_HDR_DISPLAY && ENABLE_PIXEL_FORMAT_RGBA16F
    @cxx
    @implementation
    @MainActor
    override func setDynamicRangeLimit(
        _ dynamicRangeLimit: WebCore.PlatformDynamicRangeLimit,
        _ currentEDRHeadroom: Float,
        _ suppressEDR: Bool
    ) {
        let limitChanged = m_dynamicRangeLimit.value() != dynamicRangeLimit.value()
        let headroomChanged = m_suppressEDR != suppressEDR || m_currentEDRHeadroom != currentEDRHeadroom
        if !limitChanged && !headroomChanged {
            return
        }
        withProtectedSelf(self) {
            m_dynamicRangeLimit = dynamicRangeLimit
            m_currentEDRHeadroom = currentEDRHeadroom
            m_suppressEDR = suppressEDR

            dynamicRangeLimitDidChange()
            updateContentsHeadroom()
            startUpdateLoopIfNeeded()
        }
    }

    @cxx
    @implementation
    @MainActor
    override func getEffectiveDynamicRangeLimitValue() -> WebKit.WebModelPlayer.OptionalDouble {
        let limit = WebCore.effectiveDynamicRangeLimit(m_dynamicRangeLimit, m_suppressEDR)
        return .init(Double(limit.value()))
    }

    @MainActor
    private func updateContentsHeadroom() {
        let visionProHeadroom: Float = 2
        let contentsHeadroom = min(
            visionProHeadroom,
            WebCore.headroomForDynamicRangeLimit(m_dynamicRangeLimit, m_currentEDRHeadroom, m_suppressEDR)
        )
        if abs(contentsHeadroom - m_lastSentContentsHeadroom) < 0.01 {
            return
        }
        if let model = m_currentModel.get(), hasAnyLoadedChild() {
            m_lastSentContentsHeadroom = contentsHeadroom
            model.updateContentsHeadroom(contentsHeadroom)
        }
    }

    @cxx
    @implementation
    @MainActor
    func updateScreenHeadroom(_ currentEDRHeadroom: Float, _ suppressEDR: Bool) {
        m_currentEDRHeadroom = currentEDRHeadroom
        m_suppressEDR = suppressEDR
        updateContentsHeadroom()
    }

    @MainActor
    private func dynamicRangeLimitDidChange() {
        let newIsStandard = m_dynamicRangeLimit.value() == WebCore.PlatformDynamicRangeLimit.standard().value()
        if newIsStandard == m_usingStandardDynamicRange {
            return
        }
        var pendingReloads = WebKit.WebModelPlayer.PendingReloadVector()
        for nodeID in Array(m_hostedModelKeys) {
            guard let modelSource = state.hostedModel(nodeID)?.cachedModelSource,
                let animationState = Optional(fromCxx: self.currentAnimationState(nodeID))
            else {
                continue
            }
            pendingReloads.append(consuming: .init(nodeID, modelSource, animationState))
        }
        if pendingReloads.isEmpty() {
            #if ENABLE_SPATIAL_PORTAL
            if state.hostedModels.isEmpty && hasPromotedDOMContent() {
                releaseModelResources()
                _ = ensurePortalContentBacking()
            }
            #endif
            return
        }
        reloadForDynamicRange(consuming: pendingReloads)
    }
    #endif

    // MARK: Client notifications and the environment map

    @cxx
    @implementation
    @MainActor
    override func visibilityStateDidChange() {
        guard let client = m_client.get(), !WebKit.WebModelPlayer.disableReloading(), !client.isVisible() else {
            return
        }
        guard m_page.get() != nil else {
            return
        }
        withProtectedSelf(self) {
            client.didUnload(self)
        }
    }

    @MainActor
    private func notifyClientDidFinishLoading() {
        guard let client = m_client.get() else {
            return
        }
        withProtectedSelf(self) {
            var notifiedAnyone = false
            for nodeID in Array(m_hostedModelKeys) {
                guard let hosted = state.hostedModel(nodeID), hosted.pendingClientFinishLoadingNotification else {
                    continue
                }
                hosted.pendingClientFinishLoadingNotification = false
                notifiedAnyone = true

                client.didFinishLoading(self, nodeID)

                if m_currentModel.get() != nil {
                    let bounds = boundingBoxCenterAndExtents(nodeID)
                    client.didUpdateBoundingBox(self, nodeID, bounds.first, bounds.second)
                }
            }
            if !notifiedAnyone {
                return
            }
            notifyEntityTransformUpdated()
            if !m_environmentMapPushedToCurrentModel {
                pushEnvironmentMapToModel()
            }
        }
    }

    @MainActor
    private func notifyEntityTransformUpdated() {
        #if ENABLE_SPATIAL_PORTAL
        if isSpatialPortal() {
            m_needsEntityTransformNotification = false
            notifyPortalTransformUpdated()
            return
        }
        #endif
        guard let model = m_currentModel.get(), let client = m_client.get(),
            let entityTransform = Optional(fromCxx: model.entityTransform())
        else {
            return
        }
        m_needsEntityTransformNotification = false
        let transform = WebCore.TransformationMatrix(entityTransform.v)
        withProtectedSelf(self) {
            for nodeID in Array(m_hostedModelKeys) {
                client.didUpdateEntityTransform(self, nodeID, transform)
            }
        }
    }

    @cxx
    @implementation
    @MainActor
    func pushEnvironmentMapToModel() {
        guard let currentModel = m_currentModel.get() else {
            return
        }
        #if ENABLE_SPATIAL_PORTAL
        switch m_environmentMapKind {
        case .None:
            currentModel.removeEnvironmentMap()
            m_environmentMapPushedToCurrentModel = true
            startUpdateLoopIfNeeded()
            return
        case .Default:
            currentModel.setDefaultEnvironmentMap()
            m_environmentMapPushedToCurrentModel = true
            startUpdateLoopIfNeeded()
            return
        case .Custom:
            break
        @unknown default:
            preconditionFailure("Not reached")
        }
        #else
        if m_environmentMapKind != .Custom {
            return
        }
        #endif
        guard let data = Optional(fromCxx: m_environmentMap) else {
            return
        }
        let hostedModels = Array(m_hostedModelKeys).lazy.compactMap { self.state.hostedModel($0) }
        guard let loader = hostedModels.first(where: { $0.didFinishLoading && $0.loader != nil })?.loader else {
            return
        }
        let environmentMapData = data.ptr().createNSData().get() as Foundation.Data? ?? Foundation.Data()
        let environmentMap = loader.loadEnvironmentMap(environmentMapData)
        if let environmentMap {
            currentModel.setEnvironmentMap(consuming: makeUpdateTextureDescriptor(environmentMap))
        }
        m_environmentMapPushedToCurrentModel = true
        startUpdateLoopIfNeeded()

        if let client = m_client.get() {
            withProtectedSelf(self) {
                client.didFinishEnvironmentMapLoading(self, environmentMap != nil)
            }
        }
    }
}

#if ENABLE_SPATIAL_PORTAL
extension WebKit.WebModelPlayer {
    private static let portalContentBufferFrameCount: UInt32 = 3
    private static let portalRenderRetryLimit: UInt32 = 30

    // MARK: Portal transform and promoted children

    @cxx
    @implementation
    @MainActor
    func setPortalTransformValue(_ portalTransform: WebCore.UsedPortalTransform) {
        m_portalTransform = .init(portalTransform)
        if let model = m_currentModel.get() {
            withProtectedSelf(self) {
                model.setPortalTransform(portalTransform)
                notifyPortalTransformUpdated()
                startUpdateLoopIfNeeded()
            }
        }
    }

    @cxx
    @implementation
    @MainActor
    override func setPortalAction(_ kind: WebCore.PortalActionKind) {
        if m_portalAction == kind {
            return
        }
        m_portalAction = kind
        if m_portalAction == .None {
            m_orbitSimulator.get()?.reset()
            m_initialPoint = .init()
        }
        if let model = m_currentModel.get() {
            withProtectedSelf(self) {
                model.setStageMode(effectiveStageMode())
                notifyPortalTransformUpdated()
                startUpdateLoopIfNeeded()
            }
        }
    }

    @cxx
    @implementation
    @MainActor
    func hasPromotedDOMContent() -> Bool {
        isSpatialPortal() && !m_portalPromotedChildren.isEmpty()
    }

    @cxx
    @implementation
    @MainActor
    override func hostsPortalPromotedChild(_ nodeID: WebCore.NodeIdentifier) -> Bool {
        m_displayedPortalChildren.contains(nodeID)
    }

    @cxx
    @implementation
    @MainActor
    func setPortalPromotedChildrenValue(_ children: WebKit.WebModelPlayer.PortalPromotedChildVector) {
        withProtectedSelf(self) {
            m_portalPromotedChildren = children
            resolvePortalPromotedChildren()
        }
    }

    @cxx
    @implementation
    @MainActor
    override func portalPromotedChildDidPaint() {
        m_portalContentBufferFrames = Self.portalContentBufferFrameCount
        m_portalRenderRetries = 0
        startUpdateLoopIfNeeded()
    }

    @MainActor
    private func retryRenderForPortalContent() {
        if !hasPromotedDOMContent() {
            return
        }
        let retries = m_portalRenderRetries
        // Wraps; the 2^32 calls that would restart the retries are not reachable.
        m_portalRenderRetries &+= 1
        if retries >= Self.portalRenderRetryLimit {
            m_isUpdateLoopRunning = false
            return
        }
        m_isUpdateLoopRunning = true
        scheduleUpdateIfNeeded()
    }

    @MainActor
    private func ensurePortalContentBacking() -> Bool {
        if m_currentModel.get() != nil {
            return true
        }
        guard hasPromotedDOMContent(), let portalLayoutSize = Optional(fromCxx: m_portalLayoutSize),
            !portalLayoutSize.isEmpty()
        else {
            return false
        }
        if !ensureModelBacking(portalLayoutSize) {
            return false
        }
        m_currentModel.get()?.setStageMode(effectiveStageMode())
        notifyPortalTransformUpdated()
        startUpdateLoopIfNeeded()
        return true
    }

    // MARK: Anchoring

    @cxx
    @implementation
    @MainActor
    func setAnchorValue(
        _ nodeID: WebCore.NodeIdentifier,
        _ anchorNode: WebKit.WebModelPlayer.OptionalNodeIdentifier,
        _ placement: WTF.String
    ) {
        let hosted = ensureHostedModel(nodeID)
        let anchor = Optional(fromCxx: anchorNode)
        if hosted.anchorNode?.toUInt64() == anchor?.toUInt64() && hosted.anchorPlacementName == placement {
            return
        }
        hosted.anchorNode = anchor
        hosted.anchorPlacementName = placement
        hosted.anchorCorrection = nil
        if m_currentModel.get() == nil {
            return
        }
        pushPortalChildTransform(nodeID)
        pushAnchoredPortalChildTransforms(nodeID)
        startUpdateLoopIfNeeded()
    }

    @MainActor
    private func portalChildTransform(_ nodeID: WebCore.NodeIdentifier) -> WebKit.WebModelPlayer.OptionalTransformationMatrix {
        guard let transform = state.hostedModel(nodeID)?.childTransform else {
            return .init()
        }
        return .init(transform)
    }

    @MainActor
    private func isAnchoredTo(_ nodeID: WebCore.NodeIdentifier, _ ancestorNode: WebCore.NodeIdentifier) -> Bool {
        var anchorNode = state.hostedModel(nodeID)?.anchorNode
        var step = 0
        while let current = anchorNode, step < state.hostedModels.count {
            if current.toUInt64() == ancestorNode.toUInt64() {
                return true
            }
            anchorNode = state.hostedModel(current)?.anchorNode
            step += 1
        }
        return false
    }

    @MainActor
    private func pushAnchoredPortalChildTransforms(_ anchorNode: WebCore.NodeIdentifier) {
        for nodeID in Array(m_hostedModelKeys) where isAnchoredTo(nodeID, anchorNode) {
            pushPortalChildTransform(nodeID)
        }
    }

    // MARK: Displayed portal children

    @MainActor
    private func setDisplayedPortalChildren(_ nodeIDs: WebKit.WebModelPlayer.NodeIdentifierVector) {
        var displayed = WebKit.WebModelPlayer.NodeIdentifierVector()
        for index in 0..<nodeIDs.size() {
            let rootNodeID = nodeIDs[index]
            let quadCount = m_portalChildQuads.size()
            let hasQuad = (0..<quadCount).contains { m_portalChildQuads[$0].rootNodeID.toUInt64() == rootNodeID.toUInt64() }
            if hasQuad {
                displayed.append(consuming: rootNodeID)
            }
        }
        let unchanged =
            m_displayedPortalChildren.size() == displayed.size()
            && (0..<displayed.size()).allSatisfy { m_displayedPortalChildren[$0].toUInt64() == displayed[$0].toUInt64() }
        if unchanged {
            return
        }
        m_displayedPortalChildren = displayed
        if let client = m_client.get() {
            withProtectedSelf(self) {
                client.didUpdateHostedPortalChildren(self)
            }
        }
    }

    @MainActor
    private func notifyPortalTransformUpdated() {
        guard let model = m_currentModel.get(), let client = m_client.get() else {
            return
        }
        if let transform = Optional(fromCxx: model.resolvedPortalTransform()) {
            withProtectedSelf(self) {
                client.didUpdatePortalTransform(self, WebCore.TransformationMatrix(transform.v))
            }
        }
    }

    @MainActor
    private func resolvePortalPromotedChildren() {
        withProtectedSelf(self) {
            if state.hostedModels.isEmpty && !hasPromotedDOMContent() {
                m_portalChildQuads = .init()
                m_portalPromotedChildrenNeedResolution = false
                releaseModelResources()
                m_contentsDisplayDelegate.get()?.setDisplayBuffer(WTF.MachSendRight())
                scheduleDisplayUpdate()
                return
            }

            _ = ensurePortalContentBacking()

            var quads = WebKit.WebModelPlayer.PortalChildQuadVector()
            quads.reserveCapacity(m_portalPromotedChildren.size())
            var unresolvedRoots = WebKit.WebModelPlayer.NodeIdentifierVector()
            for index in 0..<m_portalPromotedChildren.size() {
                let rootNodeID = m_portalPromotedChildren[index].rootNodeID
                let layer = m_portalPromotedChildren[index].layer.get()
                guard let backing = Optional(fromCxx: WebKit.WebModelPlayer.portalLayerBacking(layer)) else {
                    if !unresolvedRoots.contains(rootNodeID) {
                        unresolvedRoots.append(consuming: rootNodeID)
                    }
                    continue
                }
                quads.append(
                    consuming: WebKit.PortalChildQuad(
                        nodeID: m_portalPromotedChildren[index].nodeID,
                        rootNodeID: rootNodeID,
                        bufferSet: backing.bufferSet,
                        isOpaque: backing.isOpaque,
                        quadRectInChildSpace: m_portalPromotedChildren[index].quadRectInChildSpace,
                        childOriginInPortal: m_portalPromotedChildren[index].childOriginInPortal,
                        transform: m_portalPromotedChildren[index].transform
                    )
                )
            }

            if !unresolvedRoots.isEmpty() {
                var resolved = WebKit.WebModelPlayer.PortalChildQuadVector()
                for index in 0..<quads.size() where !unresolvedRoots.contains(quads[index].rootNodeID) {
                    resolved.append(consuming: quads[index])
                }
                quads = resolved
            }

            m_portalPromotedChildrenNeedResolution = !unresolvedRoots.isEmpty()

            let limit = Int(WebModel.maximumPortalContentSources)
            if quads.size() > limit {
                let firstRootOverLimit = quads[limit].rootNodeID.toUInt64()
                let firstQuadOfThatRoot = (0..<limit).first { quads[$0].rootNodeID.toUInt64() == firstRootOverLimit } ?? limit
                quads.shrink(firstQuadOfThatRoot)
            }

            if portalChildQuadsAreEqual(quads, m_portalChildQuads) {
                if m_portalPromotedChildrenNeedResolution {
                    startUpdateLoopIfNeeded()
                }
                return
            }

            m_portalChildQuads = quads
            m_portalContentBufferFrames = Self.portalContentBufferFrameCount
            setDisplayedPortalChildren(m_displayedPortalChildren)

            if let model = m_currentModel.get() {
                model.setPortalChildQuads(consuming: quads)
            }

            startUpdateLoopIfNeeded()
        }
    }

    @MainActor
    private func pushPortalChildTransform(_ nodeID: WebCore.NodeIdentifier) {
        guard let model = m_currentModel.get(), let hosted = state.hostedModel(nodeID), isSpatialPortal() else {
            return
        }

        var chain = [hosted]
        var anchor = state.loadedAnchor(of: hosted)
        while let current = anchor {
            if chain.count >= state.hostedModels.count {
                logAnchorChainCycle(nodeID)
                chain = [hosted]
                break
            }
            chain.append(current)
            anchor = state.loadedAnchor(of: current)
        }

        var transform = WebCore.TransformationMatrix()
        for index in chain.indices.reversed() {
            let current = chain[index]
            if index + 1 < chain.count {
                transform = transform * current.anchorPlacementTransform(chain[index + 1])
            }
            transform = transform * childTransformInAnchorFrame(current.childTransform ?? WebCore.TransformationMatrix(), transform)
        }
        model.setPortalChildTransform(nodeID, WebModel.Float4x4(WebKit.RemoteMeshProxy.matrixOf(transform)))
    }
}

extension WebModelPlayerHostedModel {
    func anchorPlacementTransform(_ anchor: WebModelPlayerHostedModel) -> WebCore.TransformationMatrix {
        guard let anchorLoader = anchor.loader, !anchorPlacementName.isEmpty() else {
            return WebCore.TransformationMatrix()
        }

        let cssPixelsPerMeter = Float(WebCore.CSS.pixelsPerCm * 100)
        let placementName: Swift.String = anchorPlacementName.createNSString().get() ?? ""
        var placementMatrix = anchorLoader.anchorPlacementNamed(placementName)
        let translation = SIMD3<Float>(placementMatrix.columns.3.x, placementMatrix.columns.3.y, placementMatrix.columns.3.z)
        placementMatrix.columns.3 = SIMD4<Float>(translation * cssPixelsPerMeter, 1)

        let placement = WebCore.TransformationMatrix(placementMatrix)
        var decomposition = WebCore.TransformationMatrix.Decomposed4Type()
        if !placement.decompose4(&decomposition) {
            return WebCore.TransformationMatrix()
        }

        if anchorCorrection == nil {
            let rotation = decomposition.quaternion
            anchorCorrection = WebCore.TransformationMatrix.fromQuaternion(
                WebCore.Quaternion(x: -rotation.x, y: -rotation.y, z: -rotation.z, w: rotation.w)
            )
        }
        return placement * (anchorCorrection ?? WebCore.TransformationMatrix())
    }
}

extension WebModelPlayerState {
    func loadedAnchor(of child: WebModelPlayerHostedModel) -> WebModelPlayerHostedModel? {
        guard let anchorNode = child.anchorNode, let anchor = hostedModel(anchorNode), anchor.loader != nil else {
            return nil
        }
        return anchor
    }
}
#endif

extension WebKit.ModelDisplayBufferDisplayDelegate {
    @cxx
    @implementation
    override func prepareToDelegateDisplay(_ layer: WebCore.PlatformCALayer) {
        layer.setOpaque(false)
        layer.setContentsScale(m_contentsScale)
        layer.setContentsFormat(m_contentsFormat)
    }

    @cxx
    @implementation
    override func display(_ layer: WebCore.PlatformCALayer) {
        if m_displayBuffer.sendRight() != mach_port_t(MACH_PORT_NULL) {
            layer.setContentsFormat(m_contentsFormat)
            setDelegatedContents(layer)
        } else {
            layer.clearContents()
        }
        m_modelPlayer.get().get()?.scheduleUpdateIfNeeded()
    }

    @cxx
    @implementation
    override func orientation() -> WebCore.GraphicsLayerCompositingCoordinatesOrientation {
        .TopDown
    }

    @cxx
    @implementation
    func setContentsFormat(_ contentsFormat: WebCore.ContentsFormat) {
        m_contentsFormat = contentsFormat
    }
}

#if ENABLE_SPATIAL_PORTAL
private func childTransformInAnchorFrame(
    _ childTransform: WebCore.TransformationMatrix,
    _ anchorFrame: WebCore.TransformationMatrix
) -> WebCore.TransformationMatrix {
    var decomposition = WebCore.TransformationMatrix.Decomposed4Type()
    if !anchorFrame.decompose4(&decomposition) {
        return childTransform
    }

    let scale = max(abs(decomposition.scaleX), abs(decomposition.scaleY), abs(decomposition.scaleZ))
    if scale <= Double(Float.ulpOfOne) {
        return childTransform
    }

    var result = childTransform
    result.setM41(result.m41() / scale)
    result.setM42(result.m42() / scale)
    result.setM43(result.m43() / scale)
    return result
}

private func portalChildQuadsAreEqual(
    _ a: WebKit.WebModelPlayer.PortalChildQuadVector,
    _ b: WebKit.WebModelPlayer.PortalChildQuadVector
) -> Bool {
    if a.size() != b.size() {
        return false
    }
    for index in 0..<a.size() where !(a[index] == b[index]) {
        return false
    }
    return true
}
#endif

// The identifiers of the first count descriptors.
private func resourceIdentifiers(
    _ count: Int,
    _ identifier: (Int) -> WebModel.TypedResourceId
) -> WebModel.VectorTypedResourceId {
    var result = WebModel.VectorTypedResourceId()
    result.reserveCapacity(count)
    for index in 0..<count {
        result.append(consuming: identifier(index))
    }
    return result
}

private func layoutUnitDifference(_ a: WebCore.LayoutUnit, _ b: WebCore.LayoutUnit) -> Float {
    (a - b).toFloat()
}

private func pixelSize(_ size: WebCore.LayoutSize, _ deviceScaleFactor: Float) -> WebCore.IntSize {
    var scaled = size
    scaled.scale(deviceScaleFactor)
    return WebCore.IntSize(
        Int32(truncatingIfNeeded: scaled.width().toUnsigned()),
        Int32(truncatingIfNeeded: scaled.height().toUnsigned())
    )
}

private func dragToRotationFactor() -> Float {
    let factor = UserDefaults.standard.float(forKey: "WebKitModelDragToRotationMultiplier")
    return factor > 0 ? factor : 1
}

// Retains the player across re-entrant ModelPlayerClient callbacks so the client dropping its RefPtr<ModelPlayer> cannot UAF self.
@inline(never)
@MainActor
private func withProtectedSelf<R>(_ protectedSelf: consuming WebKit.WebModelPlayer, _ body: @MainActor () -> R) -> R {
    withExtendedLifetime(protectedSelf) {
        body()
    }
}

// Keeps v when it equals a bound, so -0.0 stays -0.0 against a +0.0 bound, which min(max(v, lo), hi) does not; NaN passes through
// either way.
private func clamped<T: Comparable>(_ v: T, _ lo: T, _ hi: T) -> T {
    v < lo ? lo : (hi < v ? hi : v)
}

#endif
