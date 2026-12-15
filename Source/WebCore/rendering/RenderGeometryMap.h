/*
 * Copyright (C) 2012 Apple Inc. All rights reserved.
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

#pragma once

#include "FloatPoint.h"
#include "FloatQuad.h"
#include "LayoutSize.h"
#include "RenderCoreSwiftViews.h"
#include "RenderObject.h"
#include "TransformationMatrix.h"
#include <wtf/SwiftBridging.h>

namespace WebCore {

class RenderElement;
class RenderFragmentedFlow;
class RenderLayer;
class RenderLayerModelObject;
class RenderView;
class TransformState;

// Private bridge class imported only by RenderGeometryMap.swift for RenderGeometryMap's Swift implementation.
class RenderGeometryMapBridge {
    friend class RenderGeometryMap;
    RenderGeometryMapBridge() = delete;

    static uint64_t swiftCreate(uint8_t rawFlags);
    static void swiftDestroy(uint64_t handle);
    static uint8_t swiftMapCoordinatesFlags(uint64_t handle);
    static FloatPoint swiftMapPointToContainer(uint64_t handle, FloatPoint, const RenderLayerModelObject*);
    static FloatQuad swiftMapRectToContainer(uint64_t handle, FloatRect, const RenderLayerModelObject*);
    static void swiftPushMappingsToAncestorLayer(uint64_t handle, const RenderLayer*, const RenderLayer* ancestorLayer, bool respectTransforms);
    static void swiftPopMappingsToAncestorLayer(uint64_t handle, const RenderLayer*);
    static void swiftPushMappingsToAncestorElement(uint64_t handle, const RenderElement*, const RenderLayerModelObject* ancestorRenderer);
    static void swiftPopMappingsToAncestorElement(uint64_t handle, const RenderLayerModelObject*);
    static void swiftPushOffset(uint64_t handle, const RenderObject*, LayoutSize, bool accumulatingTransform, bool isNonUniform, bool isFixedPosition, bool hasTransform);
    static void swiftPushTransform(uint64_t handle, const RenderObject*, TransformationMatrix, bool accumulatingTransform, bool isNonUniform, bool isFixedPosition, bool hasTransform);
    static void swiftPushView(uint64_t handle, const RenderObject*, LayoutSize scrollOffset, bool hasTransform, TransformationMatrix);
    static void swiftPushRenderFragmentedFlow(uint64_t handle, const RenderObject*);

    static const RenderElement* callPushMappingToContainer(uint64_t handle, const RenderElement&, const RenderLayerModelObject* ancestorRenderer);
    static void mapRendererLocalToContainer(const RenderObject&, const RenderLayerModelObject* container, NOESCAPE TransformStateView, uint8_t rawFlags);
} SWIFT_PRIVATE_FILEID("WebCore/RenderGeometryMap.swift");

// Can be used while walking the Renderer tree to cache data about offsets and transforms.
class RenderGeometryMap {
    WTF_MAKE_NONCOPYABLE(RenderGeometryMap);
public:
    NODELETE explicit RenderGeometryMap(OptionSet<MapCoordinatesMode> = MapCoordinatesMode::UseTransforms);
    ~RenderGeometryMap();

    OptionSet<MapCoordinatesMode> mapCoordinatesFlags() const;

    FloatRect absoluteRect(const FloatRect& rect) const
    {
        return mapToContainer(rect, nullptr).boundingBox();
    }

    // Map to a container. Will assert that the container has been pushed onto this map.
    // A null container maps through the RenderView (including its scale transform, if any).
    // If the container is the RenderView, the scroll offset is applied, but not the scale.
    FloatPoint mapToContainer(const FloatPoint&, const RenderLayerModelObject*) const;
    FloatQuad mapToContainer(const FloatRect&, const RenderLayerModelObject*) const;

    // Called by code walking the renderer or layer trees.
    void pushMappingsToAncestor(const RenderLayer*, const RenderLayer* ancestorLayer, bool respectTransforms = true);
    void popMappingsToAncestor(const RenderLayer*);
    void pushMappingsToAncestor(const RenderElement*, const RenderLayerModelObject* ancestorRenderer);
    void popMappingsToAncestor(const RenderLayerModelObject*);

    // The following methods should only be called by renderers inside a call to pushMappingsToAncestor().

    // Push geometry info between this renderer and some ancestor. The ancestor must be its container() or some
    // stacking context between the renderer and its container.
    void push(const RenderObject*, const LayoutSize&, bool accumulatingTransform = false, bool isNonUniform = false, bool isFixedPosition = false, bool hasTransform = false);
    void push(const RenderObject*, const TransformationMatrix&, bool accumulatingTransform = false, bool isNonUniform = false, bool isFixedPosition = false, bool hasTransform = false);

    // RenderView gets special treatment, because it applies the scroll offset only for elements inside in fixed position.
    void pushView(const RenderView*, const LayoutSize& scrollOffset, const TransformationMatrix* = nullptr);
    void pushRenderFragmentedFlow(const RenderFragmentedFlow*);

private:
    friend class RenderGeometryMapBridge;
    struct BorrowedHandleTag { };
    RenderGeometryMap(BorrowedHandleTag, uint64_t handle)
        : m_handle(handle)
        , m_ownsHandle(false)
    {
    }

    uint64_t m_handle { 0 };
    bool m_ownsHandle { true };
};

} // namespace WebCore
