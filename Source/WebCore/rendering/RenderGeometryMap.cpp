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

#include "config.h"
#include "RenderGeometryMap.h"

#include "RenderElement.h"
#include "RenderFragmentedFlow.h"
#include "RenderLayer.h"
#include "RenderView.h"
#include "TransformState.h"

namespace WebCore {

RenderGeometryMap::RenderGeometryMap(OptionSet<MapCoordinatesMode> flags)
    : m_handle(RenderGeometryMapBridge::swiftCreate(flags.toRaw()))
{
}

RenderGeometryMap::~RenderGeometryMap()
{
    if (m_ownsHandle)
        RenderGeometryMapBridge::swiftDestroy(m_handle);
}

OptionSet<MapCoordinatesMode> RenderGeometryMap::mapCoordinatesFlags() const
{
    return OptionSet<MapCoordinatesMode>::fromRaw(RenderGeometryMapBridge::swiftMapCoordinatesFlags(m_handle));
}

FloatPoint RenderGeometryMap::mapToContainer(const FloatPoint& p, const RenderLayerModelObject* container) const
{
    return RenderGeometryMapBridge::swiftMapPointToContainer(m_handle, p, container);
}

FloatQuad RenderGeometryMap::mapToContainer(const FloatRect& rect, const RenderLayerModelObject* container) const
{
    return RenderGeometryMapBridge::swiftMapRectToContainer(m_handle, rect, container);
}

void RenderGeometryMap::pushMappingsToAncestor(const RenderElement* renderer, const RenderLayerModelObject* ancestorRenderer)
{
    RenderGeometryMapBridge::swiftPushMappingsToAncestorElement(m_handle, renderer, ancestorRenderer);
}

void RenderGeometryMap::pushMappingsToAncestor(const RenderLayer* layer, const RenderLayer* ancestorLayer, bool respectTransforms)
{
    RenderGeometryMapBridge::swiftPushMappingsToAncestorLayer(m_handle, layer, ancestorLayer, respectTransforms);
}

void RenderGeometryMap::push(const RenderObject* renderer, const LayoutSize& offsetFromContainer, bool accumulatingTransform, bool isNonUniform, bool isFixedPosition, bool hasTransform)
{
    RenderGeometryMapBridge::swiftPushOffset(m_handle, renderer, offsetFromContainer, accumulatingTransform, isNonUniform, isFixedPosition, hasTransform);
}

void RenderGeometryMap::push(const RenderObject* renderer, const TransformationMatrix& t, bool accumulatingTransform, bool isNonUniform, bool isFixedPosition, bool hasTransform)
{
    RenderGeometryMapBridge::swiftPushTransform(m_handle, renderer, t, accumulatingTransform, isNonUniform, isFixedPosition, hasTransform);
}

void RenderGeometryMap::pushView(const RenderView* view, const LayoutSize& scrollOffset, const TransformationMatrix* t)
{
    RenderGeometryMapBridge::swiftPushView(m_handle, view, scrollOffset, static_cast<bool>(t), t ? *t : TransformationMatrix());
}

void RenderGeometryMap::pushRenderFragmentedFlow(const RenderFragmentedFlow* fragmentedFlow)
{
    RenderGeometryMapBridge::swiftPushRenderFragmentedFlow(m_handle, fragmentedFlow);
}

void RenderGeometryMap::popMappingsToAncestor(const RenderLayerModelObject* ancestorRenderer)
{
    RenderGeometryMapBridge::swiftPopMappingsToAncestorElement(m_handle, ancestorRenderer);
}

void RenderGeometryMap::popMappingsToAncestor(const RenderLayer* ancestorLayer)
{
    RenderGeometryMapBridge::swiftPopMappingsToAncestorLayer(m_handle, ancestorLayer);
}

const RenderElement* RenderGeometryMapBridge::callPushMappingToContainer(uint64_t handle, const RenderElement& renderer, const RenderLayerModelObject* ancestorRenderer)
{
    RenderGeometryMap map(RenderGeometryMap::BorrowedHandleTag { }, handle);
    return renderer.pushMappingToContainer(ancestorRenderer, map);
}

void RenderGeometryMapBridge::mapRendererLocalToContainer(const RenderObject& renderer, const RenderLayerModelObject* container, NOESCAPE TransformStateView transformState, uint8_t rawFlags)
{
    renderer.mapLocalToContainer(container, *transformState, OptionSet<MapCoordinatesMode>::fromRaw(rawFlags));
}

} // namespace WebCore
