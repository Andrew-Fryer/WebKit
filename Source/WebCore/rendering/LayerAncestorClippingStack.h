/*
 * Copyright (C) 2019 Apple Inc. All rights reserved.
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

#include <WebCore/GraphicsLayer.h>
#include <WebCore/LayoutRect.h>
#include <WebCore/RectCorners.h>
#include <WebCore/RenderCoreSwiftViews.h>
#include <WebCore/RenderLayer.h>
#include <WebCore/ScrollTypes.h>
#include <wtf/CheckedRef.h>
#include <wtf/InlineWeakPtr.h>
#include <wtf/Noncopyable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/WeakPtr.h>

namespace WTF {
class TextStream;
}

namespace WebCore {

class RenderLayerCompositor;
class ScrollingCoordinator;

struct CompositedClipData {
    CompositedClipData(RenderLayer* layer, const LayoutRoundedRect& roundedRect, bool isOverflowScrollEntry, const RectCorners<float>& curvatures = { 1.0f, 1.0f, 1.0f, 1.0f })
        : clippingLayer(layer)
        , clipRect(roundedRect)
        , isOverflowScroll(isOverflowScrollEntry)
        , cornerCurvatures(curvatures)
    {
    }

    friend bool operator==(const CompositedClipData&, const CompositedClipData&) = default;

    InlineWeakPtr<RenderLayer> clippingLayer; // For scroller entries, the scrolling layer. For other entries, the most-descendant layer that has a clip.
    LayoutRoundedRect clipRect; // In the coordinate system of the RenderLayer that owns the stack.
    bool isOverflowScroll { false };
    RectCorners<float> cornerCurvatures { 1.0f, 1.0f, 1.0f, 1.0f };
};


// This class encapsulates the set of layers and their scrolling tree nodes representing clipping in the layer's containing block ancestry,
// but not in its paint order ancestry.
class LayerAncestorClippingStack : public CanMakeCheckedPtr<LayerAncestorClippingStack> {
    WTF_MAKE_TZONE_ALLOCATED(LayerAncestorClippingStack);
    WTF_MAKE_NONCOPYABLE(LayerAncestorClippingStack);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(LayerAncestorClippingStack);
public:
    SWIFT_UNAVAILABLE_IN_SWIFT LayerAncestorClippingStack(Vector<CompositedClipData>&&);
    ~LayerAncestorClippingStack();

    bool didBeginCheckedPtrDeletion() const
    {
        return !m_isAlive;
    }

    NODELETE bool hasAnyScrollingLayers() const;

    NODELETE bool equalToClipData(const Vector<CompositedClipData>&) const;
    bool updateWithClipData(RenderLayerCompositor&, Vector<CompositedClipData>&&);

    Vector<CompositedClipData> compositedClipData() const;

    void clear(RenderLayerCompositor&);
    void detachFromScrollingCoordinator(RenderLayerCompositor&);

    void updateScrollingNodeLayers(ScrollingCoordinator&);

    NODELETE GraphicsLayer* firstLayer() const;
    NODELETE GraphicsLayer* lastLayer() const;
    NODELETE std::optional<ScrollingNodeID> lastOverflowScrollProxyNodeID() const;

    enum class LayerRole : uint8_t { Clipping, Scrolling, ShapeMask };

    struct EntryView {
        LayoutRect clipRect;
        bool isOverflowScroll { false };
        std::optional<ScrollingNodeID> overflowScrollProxyNodeID;
    };

    size_t entryCount() const
    {
        return m_stack.size();
    }
    EntryView entryAt(size_t index) const;
    RenderLayer* entryRenderLayer(size_t index) const;
    GraphicsLayer* entryLayer(size_t index, LayerRole) const;
    void dropEntryLayer(size_t index, LayerRole);
    std::optional<ScrollingNodeID> takeEntryOverflowScrollProxyNodeID(size_t index);

    struct ClippingStackEntry {
        CompositedClipData clipData;
        Markable<ScrollingNodeID> overflowScrollProxyNodeID; // The node for repositioning the scrolling proxy layer.
        RefPtr<GraphicsLayer> clippingLayer;
        RefPtr<GraphicsLayer> scrollingLayer; // Only present for scrolling entries.
        RefPtr<GraphicsLayer> shapeMaskLayer; // Only present when the clip is not a rounded rect.

        GraphicsLayer* parentForSublayers() const
        {
            return scrollingLayer ? scrollingLayer.get() : clippingLayer.get();
        }

        GraphicsLayer* childForSuperlayers() const
        {
            return clippingLayer.get();
        }
    };

    SWIFT_UNAVAILABLE_IN_SWIFT Vector<ClippingStackEntry>& stack() LIFETIME_BOUND { return m_stack; }
    SWIFT_UNAVAILABLE_IN_SWIFT const Vector<ClippingStackEntry>& stack() const LIFETIME_BOUND { return m_stack; }

private:
    void shrinkStack(size_t newSize)
    {
        m_stack.shrink(newSize);
    }
    void truncateEntries(RenderLayerCompositor&, size_t newSize);

    // Order is ancestors to descendants.
    SWIFT_UNAVAILABLE_IN_SWIFT Vector<ClippingStackEntry> m_stack;
    SWIFT_UNAVAILABLE_IN_SWIFT bool m_isAlive { true };
} SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_RETURNED_AS_UNRETAINED_BY_DEFAULT SWIFT_PRIVATE_FILEID("WebCore/LayerAncestorClippingStack.swift");

TextStream& operator<<(TextStream&, const LayerAncestorClippingStack&);

} // namespace WebCore
