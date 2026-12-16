// Copyright (C) 2013, 2014 Apple Inc. All rights reserved.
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

// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation, NoLeadingUnderscores, AlwaysUseLowerCamelCase

#if WTF_PLATFORM_MAC

import AppKit
import QuartzCore
import WebKit_Internal
internal import WebCore
import wtf

extension WebKit.ViewGestureController {
    private static let smartMagnificationElementPadding: Float = 0.05
    private static let smartMagnificationPanScrollThreshold: Float = 100

    @cxx
    @implementation
    func platformTeardown() {
        WebKit.resetSwipeProgressTracker(self)

        m_swipeCancellationTracker.get()?.isCancelled = true

        if m_activeGestureType == .Swipe {
            removeSwipeSnapshot()
        }
    }

    private static func maximumRectangleComponentDelta(_ a: WebCore.FloatRect, _ b: WebCore.FloatRect) -> Float {
        max(abs(a.x() - b.x()), max(abs(a.y() - b.y()), max(abs(a.width() - b.width()), abs(a.height() - b.height()))))
    }

    @cxx
    @implementation
    func didCollectGeometryForSmartMagnificationGesture(
        _ gestureLocationInViewCoordinates: WebCore.FloatPoint,
        _ absoluteTargetRect: WebCore.FloatRect,
        _ visibleContentRect: WebCore.FloatRect,
        _ fitEntireRect: Bool,
        _ viewportMinimumScale: Double,
        _ viewportMaximumScale: Double
    ) {
        guard let page = m_webPageProxy.get() else {
            return
        }

        let currentScaleFactor = page.pageScaleFactor()

        #if !LOG_DISABLED
        if WebKit.LogChannel.ViewGestures().state != .Off {
            var stream = WTF.TextStream(.SingleLine)
            stream.appendUTF8("ViewGestureController::didCollectGeometryForSmartMagnificationGesture - gesture location ".utf8.span)
            stream.append(gestureLocationInViewCoordinates)
            stream.appendUTF8(" absoluteTargetRect ".utf8.span)
            stream.append(absoluteTargetRect)
            WTF.logPreformatted(WebKit.LogChannel.ViewGestures(), stream.release())
        }
        #endif

        var absoluteTargetRect = absoluteTargetRect
        var visibleContentRect = visibleContentRect
        if page.delegatesScalingToUIProcess() {
            absoluteTargetRect.scale(Float(currentScaleFactor))
            visibleContentRect.scale(Float(currentScaleFactor))
        }

        var unscaledTargetRect = absoluteTargetRect

        // If there was no usable element under the cursor, we'll scale towards the cursor instead.
        if unscaledTargetRect.isEmpty() {
            unscaledTargetRect.setLocation(gestureLocationInViewCoordinates)
        }

        unscaledTargetRect.scale(Float(1 / currentScaleFactor))
        unscaledTargetRect.inflateX(unscaledTargetRect.width() * Self.smartMagnificationElementPadding)
        unscaledTargetRect.inflateY(unscaledTargetRect.height() * Self.smartMagnificationElementPadding)

        var targetMagnification = Double(visibleContentRect.width() / unscaledTargetRect.width())

        var unscaledVisibleContentRect = visibleContentRect
        unscaledVisibleContentRect.scale(Float(1 / currentScaleFactor))
        var viewportConstrainedUnscaledTargetRect = unscaledTargetRect
        viewportConstrainedUnscaledTargetRect.intersect(unscaledVisibleContentRect)

        if unscaledTargetRect.width() > viewportConstrainedUnscaledTargetRect.width() {
            viewportConstrainedUnscaledTargetRect.setX(
                Float(
                    Double(unscaledVisibleContentRect.x()) + (Double(gestureLocationInViewCoordinates.x()) / currentScaleFactor)
                        - Double(viewportConstrainedUnscaledTargetRect.width() / 2)
                )
            )
        }
        if unscaledTargetRect.height() > viewportConstrainedUnscaledTargetRect.height() {
            viewportConstrainedUnscaledTargetRect.setY(
                Float(
                    Double(unscaledVisibleContentRect.y()) + (Double(gestureLocationInViewCoordinates.y()) / currentScaleFactor)
                        - Double(viewportConstrainedUnscaledTargetRect.height() / 2)
                )
            )
        }

        // For replaced elements like images, we want to fit the whole element
        // in the view, so scale it down enough to make both dimensions fit if possible.
        if fitEntireRect {
            targetMagnification = min(
                targetMagnification,
                Double(visibleContentRect.height() / viewportConstrainedUnscaledTargetRect.height())
            )
        }

        let minMagnification = page.minPageZoomFactor()
        let maxMagnification = page.maxPageZoomFactor()
        targetMagnification = min(max(targetMagnification, minMagnification), maxMagnification)

        // Allow panning between elements via double-tap while magnified, unless the target rect is
        // similar to the last one or the mouse has not moved, in which case we'll zoom all the way out.
        if currentScaleFactor > 1 && m_lastMagnificationGestureWasSmartMagnification {
            if Self.maximumRectangleComponentDelta(m_lastSmartMagnificationUnscaledTargetRect, unscaledTargetRect)
                < Self.smartMagnificationPanScrollThreshold
            {
                targetMagnification = 1
            }

            if m_lastSmartMagnificationOrigin == gestureLocationInViewCoordinates {
                targetMagnification = 1
            }
        }

        var targetRect = viewportConstrainedUnscaledTargetRect
        targetRect.scale(Float(targetMagnification))

        var targetOrigin = visibleContentRect.center()
        let targetCenter = targetRect.center()
        targetOrigin.move(-targetCenter.x(), -targetCenter.y())

        // Where centering the target rect leaves the scroll position, for drawing areas that apply the page scale in
        // the UI process: those can't take a destination as a layer translation, since their transform is a pure scale.
        // This is the same conversion they make of `targetOrigin` in the other direction when the web process owns the
        // scale, and `visibleContentRect` is in scaled content coordinates here (scaled by `currentScaleFactor` above).
        var targetScrollPosition = visibleContentRect.location()
        targetScrollPosition.move(-targetOrigin.x(), -targetOrigin.y())
        targetScrollPosition.scale(Float(1 / targetMagnification))

        m_initialMagnification = page.pageScaleFactor()
        m_initialMagnificationOrigin = WebCore.FloatPoint()

        commitSmartMagnification(targetMagnification, targetOrigin, targetScrollPosition)

        m_lastSmartMagnificationUnscaledTargetRect = unscaledTargetRect
        m_lastSmartMagnificationOrigin = gestureLocationInViewCoordinates

        m_lastMagnificationGestureWasSmartMagnification = true
    }

    private static func leastCommonAncestorLayer(_ layers: [CALayer?]) -> CALayer? {
        var liveLayerPathsFromRoot = [[CALayer]](repeating: [], count: layers.count)

        var shortestPathLength = Int.max

        for layerIndex in 0..<layers.count {
            var parent = layers[layerIndex]?.superlayer
            while let layer = parent {
                liveLayerPathsFromRoot[layerIndex].insert(layer, at: 0)
                shortestPathLength = min(shortestPathLength, liveLayerPathsFromRoot[layerIndex].count)
                parent = layer.superlayer
            }
        }

        for pathIndex in 0..<shortestPathLength {
            let firstPathLayer = liveLayerPathsFromRoot[0][pathIndex]
            for layerIndex in 1..<layers.count where liveLayerPathsFromRoot[layerIndex][pathIndex] !== firstPathLayer {
                return firstPathLayer
            }
        }

        return liveLayerPathsFromRoot[0][shortestPathLength]
    }

    @cxx
    @implementation
    func determineSnapshotLayerParent() -> WebKit.RetainPtrCALayer {
        if m_currentSwipeLiveLayers.size() == 1 {
            for layer in m_currentSwipeLiveLayers {
                return WebKit.RetainPtrCALayer(layer.get()?.superlayer)
            }
        }

        var liveLayers: [CALayer?] = []
        liveLayers.reserveCapacity(Int(m_currentSwipeLiveLayers.size()))
        for layer in m_currentSwipeLiveLayers {
            liveLayers.append(layer.get())
        }

        // We insert our snapshot into the first shared superlayer of the custom views' layer, above the frontmost or below the bottommost layer.
        return WebKit.RetainPtrCALayer(Self.leastCommonAncestorLayer(liveLayers))
    }

    @cxx
    @implementation
    func resetState() {
        if m_activeGestureType == .Swipe {
            if let page = m_webPageProxy.get() {
                page.interruptSyntheticMomentumScrolling()
            }
        }

        WebKit.resetSwipeProgressTracker(self)

        if let currentSwipeSnapshot = m_currentSwipeSnapshot.get() {
            _ = currentSwipeSnapshot.setVolatile(true)
        }
        m_currentSwipeSnapshot = .init()

        m_swipeCancellationTracker.get()?.isCancelled = true
        m_swipeCancellationTracker = .init(nil)

        for layer in m_currentSwipeLiveLayers {
            layer.get()?.transform = CATransform3DIdentity
        }

        m_swipeSnapshotLayer.get()?.removeFromSuperlayer()
        m_swipeSnapshotLayer = .init(nil)

        m_swipeLayer.get()?.removeFromSuperlayer()
        m_swipeLayer = .init(nil)

        m_swipeShadowLayer.get()?.removeFromSuperlayer()
        m_swipeShadowLayer = .init(nil)

        m_swipeDimmingLayer.get()?.removeFromSuperlayer()
        m_swipeDimmingLayer = .init(nil)

        m_currentSwipeLiveLayers.clear()

        if let page = m_webPageProxy.get() {
            page.navigationGestureSnapshotWasRemoved()
        }

        m_backgroundColorForCurrentSnapshot = WebCore.Color()

        m_pendingNavigation = .init()

        didEndGesture()
    }

    @cxx
    @implementation
    func reset() {
        removeSwipeSnapshot()
        resetState()
    }

    @cxx
    @implementation
    func beginSimulatedSwipeInDirectionForTesting(_ direction: SwipeDirection) -> Bool {
        let protectedItem = itemForSwipeDirection(direction)
        guard let item = protectedItem.get() else {
            return false
        }

        beginSwipeGesture(item, direction)
        return true
    }

    @cxx
    @implementation
    func completeSimulatedSwipeInDirectionForTesting(_ direction: SwipeDirection) -> Bool {
        let protectedItem = itemForSwipeDirection(direction)
        guard let item = protectedItem.get() else {
            return false
        }

        willEndSwipeGesture(item, false)
        endSwipeGesture(item, false)
        return true
    }
}

#endif // WTF_PLATFORM_MAC
