/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 *           (C) 1999 Antti Koivisto (koivisto@kde.org)
 * Copyright (C) 2003, 2006, 2007, 2009 Apple Inc. All rights reserved.
 * Copyright (C) 2010, 2012 Google Inc. All rights reserved.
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
 */

#pragma once

#include <WebCore/AffineTransform.h>
#include <WebCore/FloatPoint3D.h>
#include <WebCore/PaintPhase.h>
#include <WebCore/RenderElement.h>
#include <wtf/OptionSet.h>

namespace WebCore {

class BlendingKeyframes;
class GraphicsLayerAnimation;
class LegacyRenderSVGResourceClipper;
class PaintInfoView;
class RenderLayer;
class RenderSVGResourceClipper;
class RenderSVGResourceFilter;
class RenderSVGResourceMarker;
class RenderSVGResourceMasker;
class RenderSVGResourcePaintServer;
class SVGGraphicsElement;
class SVGPaintServerCache;
enum class SVGPaintType : bool;

namespace Style {
struct SVGMarkerResource;
struct SVGPaint;
enum class TransformResolverOption : uint8_t;
}

enum class ContentChangeType : uint8_t {
    Image,
    HDRImage,
    MaskImage,
    BackgroundImage,
    Canvas,
    CanvasPixels,
    Video,
    FullScreen,
    Model
};

enum class RenderLayerModelObjectOldStyleTag : uint8_t { OldStyle };

// Only RenderLayerModelObject and RenderLayer can make one, so only they can reach RenderLayerOwners.
class RenderLayerOwnersKey {
    friend class RenderLayer;
    friend class RenderLayerModelObject;
    RenderLayerOwnersKey() = default;
};

class RenderLayerModelObject : public RenderElement {
    WTF_MAKE_TZONE_ALLOCATED(RenderLayerModelObject);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(RenderLayerModelObject);
public:
    using PaintPhases = OptionSet<PaintPhase>;

    virtual ~RenderLayerModelObject();

    SWIFT_UNSAFE void destroyLayer();

    NODELETE bool hasSelfPaintingLayer() const;
    RenderLayer* layer() const LIFETIME_BOUND_EXCEPT_IN_SWIFT { return m_layer; }

    void styleWillChange(Style::Difference, const Style::ComputedStyle& newStyle) override;
    void styleDidChange(Style::Difference, const Style::ComputedStyle* oldStyle) override;

    // The style that styleDidChange() replaces, while styleDidChange() runs for this renderer.
    bool hasOldStyle() const { return s_styleChange.renderer == this && s_styleChange.oldStyle; }
    const Style::ComputedStyle& operator[](RenderLayerModelObjectOldStyleTag) const LIFETIME_BOUND;

    virtual bool requiresLayer() const = 0;
    bool requiresLayerForSVGIntrinsicReasons() const;
    bool hasSVGGroupingWillChangeProperty() const;
    bool hasSVG3DTransformRelatedProperty() const;

    // Returns false if the rect has no intersection with the applied clip rect. When the context specifies edge-inclusive
    // intersection, this return value allows distinguishing between no intersection and zero-area intersection.
    virtual bool applyCachedClipAndScrollPosition(RepaintRects&, const RenderLayerModelObject*, const VisibleRectContext&) const;

    virtual bool isScrollableOrRubberbandableBox() const { return false; }

    NODELETE bool shouldPlaceVerticalScrollbarOnLeft() const;

    bool startAnimation(double timeOffset, const GraphicsLayerAnimation&, const BlendingKeyframes&, const IntOutsets& filterAnimationOutsets) override;
    void animationPaused(double timeOffset, const BlendingKeyframes&) override;
    void animationFinished(const BlendingKeyframes&) override;
    void transformRelatedPropertyDidChange() override;

    bool shouldPaintSVGLeafRenderer(PaintInfoView, PaintPhases relevantPaintPhases) const;
    bool shouldPaintSVGContainerRenderer(PaintInfoView, PaintPhases relevantPaintPhases) const;

    // Provides the SVG implementation for computeVisibleRectsInContainer().
    // This lives in RenderLayerModelObject, which is the common base-class for all SVG renderers.
    std::optional<RepaintRects> computeVisibleRectsInSVGContainer(const RepaintRects&, const RenderLayerModelObject* container, const VisibleRectContext&, VisibleRectState) const;

    // Provides the SVG implementation for mapLocalToContainer().
    // This lives in RenderLayerModelObject, which is the common base-class for all SVG renderers.
    void mapLocalToSVGContainer(const RenderLayerModelObject* ancestorContainer, TransformState&, OptionSet<MapCoordinatesMode>, bool* wasFixed) const;

    void applySVGTransform(TransformationMatrix&, const SVGGraphicsElement&, const Style::ComputedStyle&, const FloatRect& boundingBox, const std::optional<AffineTransform>& preApplyTransform, const std::optional<AffineTransform>& postApplyTransform, OptionSet<Style::TransformResolverOption>) const;
    void applySVGTransform(TransformationMatrix&, const AffineTransform& svgTransform, const AffineTransform* motionTransform, const Style::ComputedStyle&, const FloatRect& boundingBox, const std::optional<AffineTransform>& preApplyTransform, const std::optional<AffineTransform>& postApplyTransform, OptionSet<Style::TransformResolverOption>) const;
    void updateHasSVGTransformFlags();
    virtual bool needsHasSVGTransformFlags() const { ASSERT_NOT_REACHED(); return false; }

    virtual std::optional<FloatPoint3D> cachedTransformOriginForReferenceBox(const Style::ComputedStyle&, const FloatRect&) const { return std::nullopt; }

    enum class SVGAttributeChangeRepaintMode : bool {
        // Issue a full repaint at the new position from inside the function.
        Issue,
        // Skip the post-mutation repaint - the caller will emit a delta repaint
        // (via repaintAfterLayoutIfNeeded()) using a pre-mutation rect snapshot.
        Defer
    };
    void updateTransformAndRepaintForSVGAfterAttributeChange(SVGAttributeChangeRepaintMode = SVGAttributeChangeRepaintMode::Issue);
    bool svgTransformAttributeChangeInducesLayerComposition();

    LayoutPoint nominalSVGLayoutLocation() const { return flooredLayoutPoint(objectBoundingBoxWithoutTransforms().minXMinYCorner()); }
    LayoutPoint objectBoundingBoxLocation() const { return flooredLayoutPoint(objectBoundingBox().minXMinYCorner()); }
    virtual LayoutPoint currentSVGLayoutLocation() const { ASSERT_NOT_REACHED(); return { }; }
    virtual void setCurrentSVGLayoutLocation(const LayoutPoint&) { ASSERT_NOT_REACHED(); }

    RenderSVGResourcePaintServer* svgFillPaintServerResourceFromStyle(const Style::ComputedStyle&) const;
    RenderSVGResourcePaintServer* svgStrokePaintServerResourceFromStyle(const Style::ComputedStyle&) const;

    void invalidateSVGPaintServerCache() const;

    RenderSVGResourceClipper* svgClipperResourceFromStyle() const;
    RenderSVGResourceFilter* svgFilterResourceFromStyle() const;
    RenderSVGResourceMasker* svgMaskerResourceFromStyle() const;
    RenderSVGResourceMarker* svgMarkerStartResourceFromStyle() const;
    RenderSVGResourceMarker* svgMarkerMidResourceFromStyle() const;
    RenderSVGResourceMarker* svgMarkerEndResourceFromStyle() const;

    LegacyRenderSVGResourceClipper* legacySVGClipperResourceFromStyle() const;

    bool pointInSVGClippingArea(const FloatPoint&) const;

    void paintSVGClippingMask(PaintInfo&, const FloatRect& objectBoundingBox) const;
    void paintSVGMask(PaintInfo&, const LayoutPoint& adjustedPaintOffset) const;
    void paintSVGEventRegion(PaintInfoView, LayoutPoint paintOffset);

    NODELETE TransformationMatrix* layerTransform() const;

    virtual void updateLayerTransform();
    void updateTransform();
    virtual void applyTransform(TransformationMatrix&, const Style::ComputedStyle&, const FloatRect& boundingBox, OptionSet<Style::TransformResolverOption>) const = 0;
    void applyTransform(TransformationMatrix&, const Style::ComputedStyle&, const FloatRect& boundingBox) const;

    virtual void invalidateCachedVisualOverflowRect() { }

    // LBSE: flag the transform-dependent bounding boxes (objectBoundingBox / strokeBoundingBox)
    // for lazy recomputation. Overridden by RenderSVGContainer / RenderSVGRoot, which cache them.
    // The deferred SVG transform-attribute flush uses it to dirty the container ancestor chain of
    // a renderer whose transform changed without a layout. No-op otherwise.
    virtual void invalidateCachedSVGTransformDependentBoundingBoxes() { }

    void invalidateCachedSVGBoundingBoxesOfAncestors() const;
    void invalidateNonScalingStrokeCachesInSubtreeForSVG(std::optional<AffineTransform> oldTransform, AffineTransform newTransform);

    NODELETE bool transformReferenceBoxIsSVGViewport() const;
    inline bool shouldUsePositionedClipping() const;

#if ASSERT_ENABLED
    bool layerAccessPreventedSlow() const;
#endif

    // Nominal transform: the element's transform relative to nominalSVGLayoutLocation(), used for painting and layers.
    // User-space transform: the same transform relative to the user space origin (0, 0), where the geometry lives.
    AffineTransform computeNominalTransform() const;
    AffineTransform computeUserSpaceTransform() const;
    AffineTransform nominalTransform() const;
    virtual void updateCachedNominalTransform() { }

    void contentChanged(ContentChangeType, std::optional<FloatRect> = std::nullopt);

    bool hasAcceleratedCompositing() const;

protected:
    RenderLayerModelObject(Type, Element&, UniqueRef<Style::ComputedStyle>&&, OptionSet<TypeFlag>, TypeSpecificFlags);
    RenderLayerModelObject(Type, Document&, UniqueRef<Style::ComputedStyle>&&, OptionSet<TypeFlag>, TypeSpecificFlags);

    void createLayer();
    SWIFT_UNSAFE void willBeDestroyed() override;

    virtual std::optional<AffineTransform> cachedNominalTransform() const { return std::nullopt; }
    virtual void updateSupplementalTransform() { }

    virtual void updateFromStyle() { }

private:
    bool createLayerIfAllowed();
    void removeOnlyThisLayerWithRepaint();
    void styleWillChangeForSwift(Style::Difference, bool clipChanged);
    bool styleDidChangeForSwift(Style::Difference, std::optional<AffineTransform> previousSVGTransform, bool fillOrStrokeChanged);
    void repaintAfterSVGTransformChangeForSwift();
    RepaintRects adjustSVGVisibleRects(RepaintRects) const;
    TransformationMatrix applySVGTransformForSwift(TransformationMatrix, TransformationMatrix cssTransform, bool hasCSSTransform, bool cssAffectedByTransformOrigin, FloatPoint3D resolvedOriginTranslate, AffineTransform svgTransform, std::optional<AffineTransform> motionTransform, std::optional<AffineTransform> preApplyTransform, std::optional<AffineTransform> postApplyTransform, OptionSet<Style::TransformResolverOption>) const;
    void didUpdateSVGTransformFlagsForSwift(bool wasTransformed);

    RenderSVGResourceMarker* svgMarkerResourceFromStyle(const Style::SVGMarkerResource&) const;

    RenderSVGResourcePaintServer* svgPaintServerResourceFromStyle(const Style::SVGPaint&, const Style::ComputedStyle&, SVGPaintType) const;

    virtual SVGPaintServerCache* svgPaintServerCache() const { return nullptr; }

    SWIFT_UNSAFE void dropLayer();
    SWIFT_UNSAFE static void dropLayerOwner(uint64_t owner, RenderLayer&);

    // RenderLayerOwners (RenderLayerOwners.swift) owns the layer; m_layerOwner is its handle for the layer's owner.
    SWIFT_UNSAFE RenderLayer* m_layer { nullptr };
    SWIFT_UNSAFE uint64_t m_layerOwner { 0 };

    struct StyleChange {
        const RenderLayerModelObject* renderer { nullptr };
        const Style::ComputedStyle* oldStyle { nullptr };
    };
    static StyleChange s_styleChange;

    // Swift retains, releases and receives one as it does a RenderObject.
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_PRIVATE_FILEID("WebCore/RenderLayerModelObjectLayer.swift");

// Pixel-snapping (== 'device pixel alignment') helpers.
NODELETE bool rendererNeedsPixelSnapping(const RenderLayerModelObject&);
NODELETE FloatRect snapRectToDevicePixelsIfNeeded(LayoutRect, const RenderLayerModelObject&);
NODELETE FloatRect snapRectToDevicePixelsIfNeeded(FloatRect, const RenderLayerModelObject&);

} // namespace WebCore

SPECIALIZE_TYPE_TRAITS_RENDER_OBJECT(RenderLayerModelObject, isRenderLayerModelObject())
