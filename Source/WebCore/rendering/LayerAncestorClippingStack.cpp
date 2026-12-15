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

#include "config.h"
#include "LayerAncestorClippingStack.h"

#include "GraphicsLayer.h"
#include "RenderLayerCompositor.h"
#include "ScrollingConstraints.h"
#include "ScrollingCoordinator.h"
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/TextStream.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(LayerAncestorClippingStack);

LayerAncestorClippingStack::LayerAncestorClippingStack(Vector<CompositedClipData>&& clipDataStack)
    : m_stack(WTF::map(WTF::move(clipDataStack), [](CompositedClipData&& clipDataEntry) { return ClippingStackEntry { WTF::move(clipDataEntry), std::nullopt, nullptr, nullptr, nullptr }; }))
{
}

// The layers' client is the backing that owns this stack, and a layer can outlive it.
LayerAncestorClippingStack::~LayerAncestorClippingStack()
{
    m_isAlive = false;
    for (auto& entry : m_stack) {
        GraphicsLayer::clear(entry.clippingLayer);
        GraphicsLayer::clear(entry.scrollingLayer);
        GraphicsLayer::clear(entry.shapeMaskLayer);
    }
}

bool LayerAncestorClippingStack::equalToClipData(const Vector<CompositedClipData>& clipDataStack) const
{
    if (m_stack.size() != clipDataStack.size())
        return false;

    for (unsigned i = 0; i < m_stack.size(); ++i) {
        if (m_stack[i].clipData != clipDataStack[i])
            return false;
    }

    return true;
}

GraphicsLayer* LayerAncestorClippingStack::firstLayer() const
{
    if (didBeginCheckedPtrDeletion())
        return nullptr;
    return m_stack.first().childForSuperlayers();
}

GraphicsLayer* LayerAncestorClippingStack::lastLayer() const
{
    if (didBeginCheckedPtrDeletion())
        return nullptr;
    return m_stack.last().parentForSublayers();
}

bool LayerAncestorClippingStack::updateWithClipData(RenderLayerCompositor& compositor, Vector<CompositedClipData>&& clipDataStack)
{
    if (didBeginCheckedPtrDeletion())
        return false;

    bool stackChanged = false;
    Vector<ScrollingNodeID> scrollingNodesToDestroy;

    auto clipEntryCount = clipDataStack.size();
    auto stackEntryCount = m_stack.size();
    for (size_t i = 0; i < clipEntryCount; ++i) {
        auto& clipDataEntry = clipDataStack[i];

        if (i >= stackEntryCount) {
            m_stack.append({ WTF::move(clipDataEntry), { }, nullptr, nullptr, nullptr });
            stackChanged = true;
            continue;
        }

        auto& existingEntry = m_stack[i];

        if (existingEntry.clipData != clipDataEntry)
            stackChanged = true;

        if (existingEntry.clipData.isOverflowScroll && !clipDataEntry.isOverflowScroll) {
            if (auto nodeID = std::exchange(existingEntry.overflowScrollProxyNodeID, std::nullopt))
                scrollingNodesToDestroy.append(*nodeID);
        }

        existingEntry.clipData = WTF::move(clipDataEntry);
    }

    for (auto nodeID : scrollingNodesToDestroy)
        compositor.unparentChildrenAndDestroyScrollingNode(nodeID);

    if (stackEntryCount > clipEntryCount) {
        truncateEntries(compositor, clipEntryCount);
        stackChanged = true;
    } else
        m_stack.shrinkToFit();

    return stackChanged;
}

Vector<CompositedClipData> LayerAncestorClippingStack::compositedClipData() const
{
    return m_stack.map([](auto& entry) {
        return entry.clipData;
    });
}

LayerAncestorClippingStack::EntryView LayerAncestorClippingStack::entryAt(size_t index) const
{
    auto& entry = m_stack[index];
    return {
        entry.clipData.clipRect.rect(),
        entry.clipData.isOverflowScroll,
        entry.overflowScrollProxyNodeID,
    };
}

RenderLayer* LayerAncestorClippingStack::entryRenderLayer(size_t index) const
{
    return m_stack[index].clipData.clippingLayer.get();
}

GraphicsLayer* LayerAncestorClippingStack::entryLayer(size_t index, LayerRole role) const
{
    if (role == LayerRole::Clipping)
        return m_stack[index].clippingLayer.get();
    if (role == LayerRole::Scrolling)
        return m_stack[index].scrollingLayer.get();
    return m_stack[index].shapeMaskLayer.get();
}

void LayerAncestorClippingStack::dropEntryLayer(size_t index, LayerRole role)
{
    if (role == LayerRole::Clipping)
        m_stack[index].clippingLayer = nullptr;
    else if (role == LayerRole::Scrolling)
        m_stack[index].scrollingLayer = nullptr;
    else
        m_stack[index].shapeMaskLayer = nullptr;
}

std::optional<ScrollingNodeID> LayerAncestorClippingStack::takeEntryOverflowScrollProxyNodeID(size_t index)
{
    return std::exchange(m_stack[index].overflowScrollProxyNodeID, std::nullopt);
}

static TextStream& operator<<(TextStream& ts, const LayerAncestorClippingStack::ClippingStackEntry& entry)
{
    ts.dumpProperty("clippingLayer"_s, entry.clipData.clippingLayer.get());
    ts.dumpProperty("clip"_s, entry.clipData.clipRect);
    ts.dumpProperty("isOverflowScroll"_s, entry.clipData.isOverflowScroll);
    ts.dumpProperty("cornerCurvatures"_s, entry.clipData.cornerCurvatures);
    if (entry.overflowScrollProxyNodeID)
        ts.dumpProperty("overflowScrollProxyNodeID"_s, entry.overflowScrollProxyNodeID);
    if (entry.clippingLayer)
        ts.dumpProperty("clippingLayer"_s, entry.clippingLayer->primaryLayerID());
    if (entry.shapeMaskLayer)
        ts.dumpProperty("shapeMaskLayer"_s, entry.shapeMaskLayer->primaryLayerID());
    if (entry.scrollingLayer)
        ts.dumpProperty("scrollingLayer"_s, entry.scrollingLayer->primaryLayerID());
    return ts;
}

TextStream& operator<<(TextStream& ts, const LayerAncestorClippingStack& clipStack)
{
    TextStream multilineStream;
    multilineStream.setIndent(ts.indent() + 2);

    {
        TextStream::GroupScope scope(ts);
        multilineStream << "LayerAncestorClippingStack";

        for (unsigned i = 0; i < clipStack.stack().size(); ++i) {
            auto& entry = clipStack.stack()[i];
            TextStream::GroupScope entryScope(multilineStream);
            multilineStream << "entry " << i;
            multilineStream << entry;
        }

        ts << multilineStream.release();
    }
    return ts;
}

} // namespace WebCore
