/*
 * Copyright (C) 2000 Lars Knoll (knoll@kde.org)
 *           (C) 2000 Antti Koivisto (koivisto@kde.org)
 *           (C) 2000 Dirk Mueller (mueller@kde.org)
 *           (C) 2004 Allan Sandfeld Jensen (kde@carewolf.com)
 * Copyright (C) 2003, 2004, 2005, 2006, 2007, 2008, 2009 Apple Inc. All rights reserved.
 * Copyright (C) 2009 Google Inc. All rights reserved.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public License
 * along with this library; see the file COPYING.LIB.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 * Boston, MA 02110-1301, USA.
 *
 */

#pragma once

#include <WebCore/AffineTransform.h>
#include <WebCore/EventRegion.h>
#include <WebCore/GraphicsContext.h>
#include <WebCore/IntRect.h>
#include <WebCore/LayoutRect.h>
#include <WebCore/PaintPhase.h>
#include <limits>
#include <wtf/HashMap.h>
#include <wtf/OptionSet.h>
#include <wtf/WeakListHashSet.h>

namespace WebCore {

class AccessibilityRegionContext;
class OverlapTestRequestClient;
class RenderBoxModelObject;
class RenderLayer;
class RenderLayerModelObject;
class RenderObject;

#if ENABLE(AX_CUSTOM_COLOR_MODE)
class AXCustomColorBackdropContext;
#endif

typedef HashMap<OverlapTestRequestClient*, IntRect> OverlapTestRequestMap;

enum class StateSavedByCaller : bool { No, Yes };

struct PaintInfoViewTarget { };

/*
 * Paint the object and its children, clipped by (x|y|w|h).
 * (tx|ty) is the calculated position of the parent
 */
struct PaintInfo : private PaintInfoViewTarget {
    friend class PaintInfoView;

    PaintInfo(GraphicsContext& newContext, const LayoutRect& newRect, PaintPhase newPhase, OptionSet<PaintBehavior> newPaintBehavior,
        RenderObject* newSubtreePaintRoot = nullptr, SingleThreadWeakListHashSet<RenderBoxModelObject>* newOutlineObjects = nullptr,
        OverlapTestRequestMap* overlapTestRequests = nullptr, const RenderLayerModelObject* newPaintContainer = nullptr,
        const RenderLayer* enclosingSelfPaintingLayer = nullptr, bool newRequireSecurityOriginAccessForWidgets = false)
            : rect(newRect)
            , phase(newPhase)
            , requireSecurityOriginAccessForWidgets(newRequireSecurityOriginAccessForWidgets)
            , paintBehavior(newPaintBehavior)
            , m_subtreePaintRoot(newSubtreePaintRoot)
            , m_paintContainer(newPaintContainer)
            , m_enclosingSelfPaintingLayer(enclosingSelfPaintingLayer)
            , m_outlineObjects(newOutlineObjects)
            , m_overlapTestRequests(overlapTestRequests)
            , m_context(&newContext)
    {
    }

    GraphicsContext& context() const LIFETIME_BOUND
    {
        ASSERT(m_context);
        return *m_context;
    }

    void setContext(GraphicsContext& context)
    {
        m_context = &context;
    }

    RenderObject* subtreePaintRoot() const
    {
        return m_subtreePaintRoot;
    }

    void setSubtreePaintRoot(RenderObject* root)
    {
        m_subtreePaintRoot = root;
    }

    const RenderLayerModelObject* paintContainer() const
    {
        return m_paintContainer;
    }

    RegionContext* regionContext() const
    {
        return m_regionContext;
    }

    void setRegionContext(RegionContext* context)
    {
        m_regionContext = context;
    }

    // Used to list outlines that should be painted by a block with inline children.
    SingleThreadWeakListHashSet<RenderBoxModelObject>* outlineObjects() const
    {
        return m_outlineObjects;
    }

    void setOutlineObjects(SingleThreadWeakListHashSet<RenderBoxModelObject>* outlineObjects)
    {
        m_outlineObjects = outlineObjects;
    }

    OverlapTestRequestMap* overlapTestRequests() const
    {
        return m_overlapTestRequests;
    }

    void setOverlapTestRequests(OverlapTestRequestMap* overlapTestRequests)
    {
        m_overlapTestRequests = overlapTestRequests;
    }

    void updateSubtreePaintRootForChildren(const RenderObject* renderer)
    {
        if (!m_subtreePaintRoot)
            return;

        // If we're the painting root, kids draw normally, and see root of nullptr.
        if (subtreePaintRoot() == renderer) {
            m_subtreePaintRoot = nullptr;
            return;
        }
    }

    bool shouldPaintWithinRoot(const RenderObject& renderer) const
    {
        return !m_subtreePaintRoot || subtreePaintRoot() == &renderer;
    }

    bool forceTextColor() const { return forceBlackText() || forceWhiteText(); }
    bool forceBlackText() const { return paintBehavior.contains(PaintBehavior::ForceBlackText); }
    bool forceWhiteText() const { return paintBehavior.contains(PaintBehavior::ForceWhiteText); }
    Color forcedTextColor() const { return forceBlackText() ? Color::black : Color::white; }

    bool skipRootBackground() const { return paintBehavior.contains(PaintBehavior::SkipRootBackground); }
    bool paintRootBackgroundOnly() const { return paintBehavior.contains(PaintBehavior::RootBackgroundOnly); }

    const RenderLayer* enclosingSelfPaintingLayer() const
    {
        return m_enclosingSelfPaintingLayer;
    }

    void applyTransform(const AffineTransform& localToAncestorTransform)
    {
        if (localToAncestorTransform.isIdentity())
            return;

        context().concatCTM(localToAncestorTransform);

        if (rect.isInfinite())
            return;

        FloatRect tranformedRect(valueOrDefault(localToAncestorTransform.inverse()).mapRect(rect));
        rect.setLocation(LayoutPoint(tranformedRect.location()));
        rect.setSize(LayoutSize(tranformedRect.size()));
    }

    EventRegionContext* eventRegionContext() const
    {
        return dynamicDowncast<EventRegionContext>(m_regionContext);
    }
    inline AccessibilityRegionContext* accessibilityRegionContext();
#if ENABLE(AX_CUSTOM_COLOR_MODE)
    inline AXCustomColorBackdropContext* axCustomColorBackdropContext();
#endif

    LayoutRect rect;
    PaintPhase phase;
    bool requireSecurityOriginAccessForWidgets { false };
    StateSavedByCaller stateSavedByCaller { StateSavedByCaller::No };
    OptionSet<PaintBehavior> paintBehavior;

private:
    SUPPRESS_FORWARD_DECL_MEMBER RenderObject* m_subtreePaintRoot { nullptr }; // used to draw just one element and its visual children
    SUPPRESS_FORWARD_DECL_MEMBER const RenderLayerModelObject* m_paintContainer { nullptr }; // the layer object that originates the current painting
    SUPPRESS_FORWARD_DECL_MEMBER const RenderLayer* m_enclosingSelfPaintingLayer { nullptr };
    RegionContext* m_regionContext { nullptr }; // For PaintPhase::EventRegion and PaintPhase::Accessibility.
    SingleThreadWeakListHashSet<RenderBoxModelObject>* m_outlineObjects { nullptr };
    OverlapTestRequestMap* m_overlapTestRequests { nullptr };
    GraphicsContext* m_context;
};

// A PaintInfo that a C++ caller lends to Swift for the duration of one call. Made from a reference, so it is never
// null; operator* is the PaintInfo.
class PaintInfoView {
public:
    PaintInfoView(PaintInfo& paintInfo LIFETIME_BOUND)
        : m_paintInfo(&paintInfo)
    {
    }

    SWIFT_UNAVAILABLE_IN_SWIFT PaintInfo& operator*() const LIFETIME_BOUND
    {
        return *static_cast<PaintInfo*>(m_paintInfo);
    }

    PaintPhase phase() const
    {
        return (**this).phase;
    }

    bool paintingDisabled() const
    {
        return (**this).context().paintingDisabled();
    }

    // The context as Swift draws through it, valid while the lent PaintInfo is.
    // FIXME: (rdar://N) Swift does not import GraphicsContext.
    LentGraphicsContext lentContext() const LIFETIME_BOUND { return LentGraphicsContext((**this).context()); }

    bool shouldPaintWithinRoot(const RenderObject& renderer) const
    {
        return (**this).shouldPaintWithinRoot(renderer);
    }

    EventRegionContext* eventRegionContext() const
    {
        return (**this).eventRegionContext();
    }

private:
    PaintInfoViewTarget* m_paintInfo;
} SWIFT_VIEW;

} // namespace WebCore
