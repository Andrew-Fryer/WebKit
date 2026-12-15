// Copyright (C) 2019, 2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private

private struct DetachedClippingStackEntry {
    var overflowScrollProxyNodeID: WebCore.ScrollingNodeID?
    var clippingLayer: WebCore.GraphicsLayer?
    var scrollingLayer: WebCore.GraphicsLayer?
    var shapeMaskLayer: WebCore.GraphicsLayer?
}

extension WebCore.LayerAncestorClippingStack {
    func entryIsOverflowScroll(_ index: Int) -> Bool {
        entryAt(index).isOverflowScroll
    }

    func entryClipRect(_ index: Int) -> WebCore.LayoutRect {
        entryAt(index).clipRect
    }

    func entryParentForSublayers(_ index: Int) -> WebCore.GraphicsLayer? {
        entryLayer(index, .Scrolling) ?? entryLayer(index, .Clipping)
    }

    func unparentAndClearLayer(_ index: Int, _ role: WebCore.LayerAncestorClippingStack.LayerRole) {
        guard let layer = entryLayer(index, role) else {
            return
        }
        dropEntryLayer(index, role)
        layer.removeFromParent()
        layer.clearClient()
    }

    private func detachEntries(from startIndex: Int, into detached: inout [DetachedClippingStackEntry]) {
        let count = entryCount()
        guard startIndex < count else {
            return
        }

        detached.reserveCapacity(detached.count + (count - startIndex))
        for index in startIndex..<count {
            let nodeID = takeEntryOverflowScrollProxyNodeID(index).value
            let clippingLayer = entryLayer(index, .Clipping)
            dropEntryLayer(index, .Clipping)
            let scrollingLayer = entryLayer(index, .Scrolling)
            dropEntryLayer(index, .Scrolling)
            let shapeMaskLayer = entryLayer(index, .ShapeMask)
            dropEntryLayer(index, .ShapeMask)
            detached.append(
                DetachedClippingStackEntry(
                    overflowScrollProxyNodeID: nodeID,
                    clippingLayer: clippingLayer,
                    scrollingLayer: scrollingLayer,
                    shapeMaskLayer: shapeMaskLayer
                )
            )
        }
    }

    /// Returns true if any entry in the clipping stack represents an overflow scroll layer.
    @cxx
    @implementation
    public func hasAnyScrollingLayers() -> Bool {
        if didBeginCheckedPtrDeletion() {
            return false
        }
        for index in 0..<entryCount() where entryIsOverflowScroll(index) {
            return true
        }
        return false
    }

    /// Destroys scrolling nodes and unparents/clears all graphics layers in the stack.
    @cxx
    @implementation
    public func clear(_ compositor: WebCore.RenderLayerCompositor) {
        if didBeginCheckedPtrDeletion() {
            return
        }
        var detachedEntries: [DetachedClippingStackEntry] = []
        detachEntries(from: 0, into: &detachedEntries)
        for entry in detachedEntries {
            if let nodeID = entry.overflowScrollProxyNodeID {
                compositor.unparentChildrenAndDestroyScrollingNode(nodeID)
            }
            if let clippingLayer = entry.clippingLayer {
                clippingLayer.removeFromParent()
                clippingLayer.clearClient()
            }
            if let scrollingLayer = entry.scrollingLayer {
                scrollingLayer.removeFromParent()
                scrollingLayer.clearClient()
            }
            if let shapeMaskLayer = entry.shapeMaskLayer {
                shapeMaskLayer.clearClient()
            }
        }
    }

    /// Detaches and destroys all overflow scroll proxy nodes from the scrolling coordinator.
    @cxx
    @implementation
    public func detachFromScrollingCoordinator(_ compositor: WebCore.RenderLayerCompositor) {
        if didBeginCheckedPtrDeletion() {
            return
        }
        var nodeIDs: [WebCore.ScrollingNodeID] = []
        nodeIDs.reserveCapacity(Int(entryCount()))
        for index in 0..<entryCount() {
            if let nodeID = takeEntryOverflowScrollProxyNodeID(index).value {
                nodeIDs.append(nodeID)
            }
        }
        for nodeID in nodeIDs {
            compositor.unparentChildrenAndDestroyScrollingNode(nodeID)
        }
    }

    /// Returns the most-descendant overflow scroll proxy scrolling node ID in the stack, if any.
    @cxx
    @implementation
    public func lastOverflowScrollProxyNodeID() -> WebCore.OptionalScrollingNodeID {
        if didBeginCheckedPtrDeletion() {
            return WebCore.OptionalScrollingNodeID()
        }
        var index = entryCount()
        while index > 0 {
            index -= 1
            let nodeID = entryAt(index).overflowScrollProxyNodeID
            if nodeID.value != nil {
                return nodeID
            }
        }
        return WebCore.OptionalScrollingNodeID()
    }

    /// Updates the scrolling coordinator's node layers for all overflow scroll entries in the stack.
    @cxx
    @implementation
    public func updateScrollingNodeLayers(_ scrollingCoordinator: WebCore.ScrollingCoordinator) {
        if didBeginCheckedPtrDeletion() {
            return
        }
        var updates: [(WebCore.ScrollingNodeID, WebCore.GraphicsLayer?)] = []
        updates.reserveCapacity(Int(entryCount()))
        for index in 0..<entryCount() {
            let entry = entryAt(index)
            if !entry.isOverflowScroll {
                continue
            }
            guard let nodeID = entry.overflowScrollProxyNodeID.value else {
                continue
            }
            updates.append((nodeID, entryLayer(index, .Scrolling)))
        }
        for (nodeID, scrollingLayer) in updates {
            scrollingCoordinator.setNodeLayers(nodeID, layer: scrollingLayer)
        }
    }

    /// Detaches and shrinks entries from `newSize` to the end of the stack.
    @cxx
    @implementation
    public func truncateEntries(_ compositor: WebCore.RenderLayerCompositor, _ newSize: Int) {
        if didBeginCheckedPtrDeletion() {
            return
        }
        var detachedEntries: [DetachedClippingStackEntry] = []
        detachEntries(from: newSize, into: &detachedEntries)
        shrinkStack(newSize)
        for entry in detachedEntries {
            if let nodeID = entry.overflowScrollProxyNodeID {
                compositor.unparentChildrenAndDestroyScrollingNode(nodeID)
            }
            if let clippingLayer = entry.clippingLayer {
                clippingLayer.removeFromParent()
                clippingLayer.clearClient()
            }
            if let scrollingLayer = entry.scrollingLayer {
                scrollingLayer.clearClient()
            }
            if let shapeMaskLayer = entry.shapeMaskLayer {
                shapeMaskLayer.clearClient()
            }
        }
    }
}
