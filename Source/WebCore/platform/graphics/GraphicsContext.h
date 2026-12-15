/*
 * Copyright (C) 2003-2026 Apple Inc. All rights reserved.
 * Copyright (C) 2008-2009 Torch Mobile, Inc.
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

#include <WebCore/AffineTransform.h>
#include <WebCore/ColorSpace.h>
#include <WebCore/ControlPart.h>
#include <WebCore/DashArray.h>
#include <WebCore/FloatRect.h>
#include <WebCore/FloatSegment.h>
#include <WebCore/FontCascade.h>
#include <WebCore/GraphicsContextState.h>
#include <WebCore/ImageBufferFormat.h>
#include <WebCore/ImageTypes.h>
#include <WebCore/IntRect.h>
#include <WebCore/Pattern.h>
#include <WebCore/PlatformGraphicsContext.h>
#include <WebCore/RasterDrawingOptions.h>
#include <WebCore/RenderingMode.h>
#include <wtf/Function.h>
#include <wtf/Noncopyable.h>
#include <wtf/TZoneMalloc.h>

#if USE(CG)
#endif

namespace WebCore {

class AffineTransform;
class Filter;
class FilterResults;
class FloatRoundedRect;
class FreeformGradient;
class Gradient;
class ImageBuffer;
class MeshGradient;
class Path;
class PlatformControl;
class SourceImage;
class SystemImage;
class TextRun;
class VideoFrame;

enum class RequiresClipToRect : bool { No, Yes };

enum class ShouldDiscardAlpha : bool { No, Yes };

namespace DisplayList {
class DisplayList;
}

struct LentGraphicsContextTarget { };

class GraphicsContext : private LentGraphicsContextTarget {
    WTF_MAKE_TZONE_ALLOCATED_EXPORT(GraphicsContext, WEBCORE_EXPORT);
    WTF_MAKE_NONCOPYABLE(GraphicsContext);
    friend class LentGraphicsContext;

public:
    // Indicates if draw operations read the sources such as NativeImage backing stores immediately
    // during draw operations.
    enum class IsDeferred : bool {
        No,
        Yes
    };
    WEBCORE_EXPORT GraphicsContext(IsDeferred = IsDeferred::No, const GraphicsContextState::ChangeFlags& = { }, InterpolationQuality = InterpolationQuality::Default);
    WEBCORE_EXPORT GraphicsContext(IsDeferred, const GraphicsContextState&);
    WEBCORE_EXPORT virtual ~GraphicsContext();

    virtual bool hasPlatformContext() const { return false; }
    virtual PlatformGraphicsContext* platformContext() const { return nullptr; }

    virtual const ColorSpace& colorSpace() const { return ColorSpace::SRGB(); }

    virtual bool paintingDisabled() const { return false; }
    virtual bool performingPaintInvalidation() const { return false; }
    virtual bool invalidatingControlTints() const { return false; }
    virtual bool invalidatingImagesWithAsyncDecodes() const { return false; }
    virtual bool detectingContentfulPaint() const { return false; }

    // Context State

    const SourceBrush& fillBrush() const LIFETIME_BOUND { ensureStateIsCurrent(); return m_state.fillBrush(); }
    const Color& fillColor() const { return fillBrush().color(); }
    const Gradient* fillGradient() const { return fillBrush().gradient(); }
    const AffineTransform& fillGradientSpaceTransform() const { return fillBrush().gradientSpaceTransform(); }
    const Pattern* fillPattern() const { return fillBrush().pattern(); }
    void setFillBrush(const SourceBrush& brush) { m_state.setFillBrush(brush); didChangeProperty(GraphicsContextState::Change::FillBrush); }
    void setFillColor(const Color& color) { m_state.setFillColor(color); didChangeProperty(GraphicsContextState::Change::FillBrush); }
    void setFillGradient(Ref<const Gradient>&& gradient, const AffineTransform& spaceTransform = { }) { ensureStateIsCurrent(); m_state.setFillGradient(WTF::move(gradient), spaceTransform); didChangeProperty(GraphicsContextState::Change::FillBrush); }
    void setFillPattern(Ref<const Pattern>&& pattern) { ensureStateIsCurrent(); m_state.setFillPattern(WTF::move(pattern)); didChangeProperty(GraphicsContextState::Change::FillBrush); }

    WindRule fillRule() const { ensureStateIsCurrent(); return m_state.fillRule(); }
    void setFillRule(WindRule fillRule) { m_state.setFillRule(fillRule); didChangeProperty(GraphicsContextState::Change::FillRule); }

    const SourceBrush& strokeBrush() const LIFETIME_BOUND { ensureStateIsCurrent(); return m_state.strokeBrush(); }
    const Color& strokeColor() const { return strokeBrush().color(); }
    const Gradient* strokeGradient() const { return strokeBrush().gradient(); }
    const AffineTransform& strokeGradientSpaceTransform() const { return strokeBrush().gradientSpaceTransform(); }
    const Pattern* strokePattern() const { return strokeBrush().pattern(); }
    void setStrokeBrush(const SourceBrush& brush) { m_state.setStrokeBrush(brush); didChangeProperty(GraphicsContextState::Change::StrokeBrush); }
    void setStrokeColor(const Color& color) { m_state.setStrokeColor(color); didChangeProperty(GraphicsContextState::Change::StrokeBrush); }
    void setStrokeGradient(Ref<const Gradient>&& gradient, const AffineTransform& spaceTransform = { }) { ensureStateIsCurrent(); m_state.setStrokeGradient(WTF::move(gradient), spaceTransform); didChangeProperty(GraphicsContextState::Change::StrokeBrush); }
    void setStrokePattern(Ref<const Pattern>&& pattern) { ensureStateIsCurrent(); m_state.setStrokePattern(WTF::move(pattern)); didChangeProperty(GraphicsContextState::Change::StrokeBrush); }

    float strokeThickness() const { ensureStateIsCurrent(); return m_state.strokeThickness(); }
    void setStrokeThickness(float thickness) { ensureStateIsCurrent(); m_state.setStrokeThickness(thickness); didChangeProperty(GraphicsContextState::Change::StrokeThickness); }

    StrokeStyle strokeStyle() const { ensureStateIsCurrent(); return m_state.strokeStyle(); }
    void setStrokeStyle(StrokeStyle style) { m_state.setStrokeStyle(style); didChangeProperty(GraphicsContextState::Change::StrokeStyle); }

    std::optional<GraphicsDropShadow> dropShadow() const { ensureStateIsCurrent(); return m_state.dropShadow(); }
    void setDropShadow(const GraphicsDropShadow& dropShadow) { ensureStateIsCurrent(); m_state.setDropShadow(dropShadow); didChangeProperty(GraphicsContextState::Change::DropShadow); }
    void clearDropShadow() { ensureStateIsCurrent(); m_state.setDropShadow(std::nullopt); didChangeProperty(GraphicsContextState::Change::DropShadow); }
    bool hasBlurredDropShadow() const { ensureStateIsCurrent(); return m_state.dropShadow() && m_state.dropShadow()->isBlurred(); }
    bool hasDropShadow() const { ensureStateIsCurrent(); return m_state.dropShadow() && m_state.dropShadow()->hasOutsets(); }

    std::optional<GraphicsStyle> style() const { ensureStateIsCurrent(); return m_state.style(); }
    void setStyle(const std::optional<GraphicsStyle>& style) { ensureStateIsCurrent(); m_state.setStyle(style); didChangeProperty(GraphicsContextState::Change::Style); }

    CompositeMode compositeMode() const { ensureStateIsCurrent(); return m_state.compositeMode(); }
    CompositeOperator compositeOperation() const { return compositeMode().operation; }
    BlendMode blendMode() const { return compositeMode().blendMode; }
    void setCompositeMode(CompositeMode compositeMode) { m_state.setCompositeMode(compositeMode); didChangeProperty(GraphicsContextState::Change::CompositeMode); }
    void setCompositeOperation(CompositeOperator operation, BlendMode blendMode = BlendMode::Normal) { setCompositeMode({ operation, blendMode }); }

    float alpha() const { ensureStateIsCurrent(); return m_state.alpha(); }
    void setAlpha(float alpha) { ensureStateIsCurrent(); m_state.setAlpha(alpha); didChangeProperty(GraphicsContextState::Change::Alpha); }

    TextDrawingModeFlags textDrawingMode() const { ensureStateIsCurrent(); return m_state.textDrawingMode(); }
    void setTextDrawingMode(TextDrawingModeFlags textDrawingMode) { m_state.setTextDrawingMode(textDrawingMode); didChangeProperty(GraphicsContextState::Change::TextDrawingMode); }

    InterpolationQuality imageInterpolationQuality() const { ensureStateIsCurrent(); return m_state.imageInterpolationQuality(); }
    void setImageInterpolationQuality(InterpolationQuality imageInterpolationQuality) { m_state.setImageInterpolationQuality(imageInterpolationQuality); didChangeProperty(GraphicsContextState::Change::ImageInterpolationQuality); }

    bool shouldAntialias() const { ensureStateIsCurrent(); return m_state.shouldAntialias(); }
    void setShouldAntialias(bool shouldAntialias) { m_state.setShouldAntialias(shouldAntialias); didChangeProperty(GraphicsContextState::Change::ShouldAntialias); }

    bool shouldSmoothFonts() const { ensureStateIsCurrent(); return m_state.shouldSmoothFonts(); }
    void setShouldSmoothFonts(bool shouldSmoothFonts) { m_state.setShouldSmoothFonts(shouldSmoothFonts); didChangeProperty(GraphicsContextState::Change::ShouldSmoothFonts); }

    // Normally CG enables subpixel-quantization because it improves the performance of aligning glyphs.
    // In some cases we have to disable to to ensure a high-quality output of the glyphs.
    bool shouldSubpixelQuantizeFonts() const { ensureStateIsCurrent(); return m_state.shouldSubpixelQuantizeFonts(); }
    void setShouldSubpixelQuantizeFonts(bool shouldSubpixelQuantizeFonts) { m_state.setShouldSubpixelQuantizeFonts(shouldSubpixelQuantizeFonts); didChangeProperty(GraphicsContextState::Change::ShouldSubpixelQuantizeFonts); }

    bool shadowsIgnoreTransforms() const { ensureStateIsCurrent(); return m_state.shadowsIgnoreTransforms(); }
    void setShadowsIgnoreTransforms(bool shadowsIgnoreTransforms) { ensureStateIsCurrent(); m_state.setShadowsIgnoreTransforms(shadowsIgnoreTransforms); didUpdateState(m_state); }
    NODELETE FloatSize platformShadowOffset(const FloatSize&) const;

    const GraphicsContextState& state() const LIFETIME_BOUND { ensureStateIsCurrent(); return m_state; }
    void mergeLastChanges(const GraphicsContextState&);
    void mergeAllChanges(const GraphicsContextState&);

#if USE(CG) || USE(SKIA)
    // Compatibility function: when all platforms implement lazy state sync, remove this.
    void didUpdateState(GraphicsContextState&) { }
#else
    // Called *after* any change to GraphicsContextState; generally used to propagate changes
    // to the platform context's state.
    virtual void didUpdateState(GraphicsContextState&) = 0;
#endif

    void didInvalidatePlatformState(GraphicsContextState::ChangeFlags properties) { ensureStateIsCurrent(); m_state.markChanged(properties); }

    void updatePlatformContextState() { ensureStateIsCurrent(); didUpdateState(m_state); }

    WEBCORE_EXPORT virtual void save(GraphicsContextState::Purpose = GraphicsContextState::Purpose::SaveRestore);
    // These return false, doing nothing, when the innermost saved state was not saved for the matching purpose.
    WEBCORE_EXPORT virtual bool restore(GraphicsContextState::Purpose = GraphicsContextState::Purpose::SaveRestore);

    // Saves and restores only the CTM, leaving the rest of the state, such as the clip, as it is.
    WEBCORE_EXPORT virtual void saveTransform();
    WEBCORE_EXPORT virtual bool restoreTransform();

    void unwindStateStack(unsigned count);
    WEBCORE_EXPORT virtual void unwindStateStack();

    unsigned stackSize() const { return m_stack.size(); }

#if USE(CG)
    // FIXME: Can we make this a why instead of a what, and then have it exist cross-platform?
    virtual bool isCALayerContext() const = 0;

    // Whether this is a GraphicsContextCG, which can lend its Swift renderer to a Swift receiver for one message at a time
    // (GraphicsContextCG::lendSwiftRenderer()).
    virtual bool canLendSwiftRenderer() const { return false; }
#endif

    virtual bool knownToHaveFloatBasedBacking() const { return false; }

    virtual RenderingMode renderingMode() const { return RenderingMode::Unaccelerated; }
    virtual std::optional<RenderingMethod> renderingMethod() const { return RenderingMethod::Local; }

    WEBCORE_EXPORT RenderingMode renderingModeForCompatibleBuffer() const;

    // Shapes

    // These draw methods will do both stroking and filling.
    // FIXME: ...except drawRect(), which fills properly but always strokes
    // using a 1-pixel stroke inset from the rect borders (of the correct
    // stroke color).
    virtual void drawRect(const FloatRect&, float borderThickness = 1) = 0;
    virtual void drawLine(const FloatPoint&, const FloatPoint&) = 0;

    virtual void drawEllipse(const FloatRect&) = 0;
    WEBCORE_EXPORT virtual void drawRaisedEllipse(const FloatRect&, const Color& ellipseColor, const Color& shadowColor);

    virtual void fillPath(const Path&) = 0;
    virtual void strokePath(const Path&) = 0;
    WEBCORE_EXPORT virtual void drawPath(const Path&);
    WEBCORE_EXPORT virtual void strokeArc(const PathArc&);
    WEBCORE_EXPORT virtual void strokeLine(const PathDataLine&);

    virtual void fillEllipse(const FloatRect& ellipse) { fillEllipseAsPath(ellipse); }
    virtual void strokeEllipse(const FloatRect& ellipse) { strokeEllipseAsPath(ellipse); }

    using RequiresClipToRect = WebCore::RequiresClipToRect;
    virtual void fillRect(const FloatRect&, RequiresClipToRect = RequiresClipToRect::Yes) = 0;
    virtual void fillRect(const FloatRect&, const Color&) = 0;
    virtual void fillRect(const FloatRect&, const Gradient&, const AffineTransform&, RequiresClipToRect = RequiresClipToRect::Yes) = 0;
    WEBCORE_EXPORT virtual void fillRect(const FloatRect&, const Gradient&);
    WEBCORE_EXPORT virtual void fillRect(const FloatRect&, const Color&, CompositeOperator, BlendMode = BlendMode::Normal);
    virtual void fillRoundedRectImpl(const FloatRoundedRect&, const Color&) = 0;
    WEBCORE_EXPORT virtual void fillRoundedRect(const FloatRoundedRect&, const Color&, BlendMode = BlendMode::Normal);
    WEBCORE_EXPORT virtual void fillRectWithRoundedHole(const FloatRect&, const FloatRoundedRect& roundedHoleRect, const Color&);

    virtual void clearRect(const FloatRect&) = 0;

    virtual void strokeRect(const FloatRect&, float lineWidth) = 0;

    virtual void setLineCap(LineCap) = 0;
    virtual void setLineDash(const DashArray&, float dashOffset) = 0;
    virtual void setLineJoin(LineJoin) = 0;
    virtual void setMiterLimit(float) = 0;

#if HAVE(SUPPORT_HDR_DISPLAY)
    virtual void setMaxEDRHeadroom(std::optional<float>) { }
    virtual float maxPaintedEDRHeadroom() const { return 1; }
    virtual float maxRequestedEDRHeadroom() const { return 1; }
    virtual void clearMaxEDRHeadrooms() { }
#endif

    // Images, Patterns, ControlParts, and Media

    IntSize compatibleImageBufferSize(const FloatSize&) const;

    WEBCORE_EXPORT virtual RefPtr<ImageBuffer> createImageBuffer(const FloatSize&, float resolutionScale = 1, const ColorSpace& = ColorSpace::SRGB(), std::optional<RenderingMode> = std::nullopt, std::optional<RenderingMethod> = std::nullopt, ImageBufferFormat = { PixelFormat::BGRA8 }) const;
    RefPtr<ImageBuffer> createImageBuffer(const FloatSize&, const ColorSpace&, PixelFormat) const;

    WEBCORE_EXPORT RefPtr<ImageBuffer> createScaledImageBuffer(const FloatSize&, const FloatSize& scale = { 1, 1 }, const ColorSpace& = ColorSpace::SRGB(), std::optional<RenderingMode> = std::nullopt, std::optional<RenderingMethod> = std::nullopt) const;
    WEBCORE_EXPORT RefPtr<ImageBuffer> createScaledImageBuffer(const FloatRect&, const FloatSize& scale = { 1, 1 }, const ColorSpace& = ColorSpace::SRGB(), std::optional<RenderingMode> = std::nullopt, std::optional<RenderingMethod> = std::nullopt) const;

    WEBCORE_EXPORT virtual RefPtr<ImageBuffer> createAlignedImageBuffer(const FloatSize&, const ColorSpace& = ColorSpace::SRGB(), std::optional<RenderingMethod> = std::nullopt) const;
    WEBCORE_EXPORT virtual RefPtr<ImageBuffer> createAlignedImageBuffer(const FloatRect&, const ColorSpace& = ColorSpace::SRGB(), std::optional<RenderingMethod> = std::nullopt) const;

    WEBCORE_EXPORT void drawNativeImage(const NativeImage&, FloatPoint destination = { }, RasterDrawingOptions = { });
    WEBCORE_EXPORT void drawNativeImage(const NativeImage&, const FloatRect& destination, RasterDrawingOptions = { });
    WEBCORE_EXPORT virtual void drawNativeImage(const NativeImage&, const FloatRect& destination, const FloatRect& source, RasterDrawingOptions = { }) = 0;

    WEBCORE_EXPORT virtual void drawSystemImage(SystemImage&, const FloatRect&);

    WEBCORE_EXPORT void drawImageBuffer(ImageBuffer&, const FloatPoint& destination, RasterDrawingOptions = { });
    WEBCORE_EXPORT void drawImageBuffer(ImageBuffer&, const FloatRect& destination, RasterDrawingOptions = { });
    WEBCORE_EXPORT virtual void drawImageBuffer(ImageBuffer&, const FloatRect& destination, const FloatRect& source, RasterDrawingOptions = { });

    WEBCORE_EXPORT void drawConsumingImageBuffer(RefPtr<ImageBuffer>, const FloatPoint& destination, RasterDrawingOptions = { });
    WEBCORE_EXPORT void drawConsumingImageBuffer(RefPtr<ImageBuffer>, const FloatRect& destination, RasterDrawingOptions = { });
    WEBCORE_EXPORT virtual void drawConsumingImageBuffer(RefPtr<ImageBuffer>, const FloatRect& destination, const FloatRect& source, RasterDrawingOptions = { });

    WEBCORE_EXPORT virtual void drawFilteredImageBuffer(ImageBuffer* sourceImage, const FloatRect& sourceImageRect, Filter&, FilterResults&);

    void drawPattern(const SourceImage&, const FloatRect& destRect, const FloatRect& tileRect, const AffineTransform& patternTransform, const FloatPoint& phase, const FloatSize& spacing, RasterDrawingOptions = { });
    virtual void drawPattern(const NativeImage&, const FloatRect& destRect, const FloatRect& tileRect, const AffineTransform& patternTransform, const FloatPoint& phase, const FloatSize& spacing, RasterDrawingOptions = { }) = 0;
    WEBCORE_EXPORT virtual void drawPattern(ImageBuffer&, const FloatRect& destRect, const FloatRect& tileRect, const AffineTransform& patternTransform, const FloatPoint& phase, const FloatSize& spacing, RasterDrawingOptions = { });

    WEBCORE_EXPORT virtual void drawControlPart(ControlPart&, const FloatRoundedRect& borderRect, float deviceScaleFactor, const ControlStyle&);

#if ENABLE(VIDEO)
    WEBCORE_EXPORT virtual void drawVideoFrame(const VideoFrame&, const FloatRect& destination, ShouldDiscardAlpha, RasterDrawingOptions = { });
#endif

    // Clipping

    virtual void resetClip() = 0;
    virtual void clip(const FloatRect&) = 0;
    WEBCORE_EXPORT virtual void clipRoundedRect(const FloatRoundedRect&);

    virtual void clipOut(const FloatRect&) = 0;
    virtual void clipOut(const Path&) = 0;
    WEBCORE_EXPORT virtual void clipOutRoundedRect(const FloatRoundedRect&);
    virtual void clipPath(const Path&, WindRule = WindRule::EvenOdd) = 0;
    // Clips to the path mapped by pathTransform, leaving the CTM unchanged.
    WEBCORE_EXPORT virtual void clipTransformedPath(const AffineTransform& pathTransform, const Path&, WindRule = WindRule::EvenOdd);
    WEBCORE_EXPORT virtual void clipToNativeImage(const NativeImage&, const FloatRect&) = 0;
    WEBCORE_EXPORT virtual IntRect clipBounds() const;

    // Text

    WEBCORE_EXPORT virtual FloatSize drawText(const FontCascade&, const TextRun&, const FloatPoint&, unsigned from = 0, std::optional<unsigned> to = std::nullopt);
    WEBCORE_EXPORT virtual void drawEmphasisMarks(const FontCascade&, const TextRun&, const AtomString& mark, const FloatPoint&, unsigned from = 0, std::optional<unsigned> to = std::nullopt);
    WEBCORE_EXPORT virtual void drawBidiText(const FontCascade&, const TextRun&, const FloatPoint&, FontCascade::CustomFontNotReadyAction = FontCascade::CustomFontNotReadyAction::DoNotPaintIfFontNotReady);

    WEBCORE_EXPORT virtual void drawGlyphs(const Font&, std::span<const GlyphBufferGlyph>, std::span<const GlyphBufferAdvance>, const FloatPoint&, FontSmoothingMode);
    // Currently needed in the base class because CoreText DrawGlyphsRecorder must use GraphicsContext instead of a DisplayList::Recorder.
    WEBCORE_EXPORT virtual void drawGlyphsImmediate(const FontBase&, std::span<const GlyphBufferGlyph>, std::span<const GlyphBufferAdvance>, const FloatPoint&, FontSmoothingMode);

    WEBCORE_EXPORT void drawDisplayList(const DisplayList::DisplayList&);
    WEBCORE_EXPORT virtual void drawDisplayList(const DisplayList::DisplayList&, ControlFactory&);
    WEBCORE_EXPORT FloatRect computeUnderlineBoundsForText(const FloatRect&, bool printing);
    WEBCORE_EXPORT void drawLineForText(const FloatRect&, bool isPrinting, bool doubleLines = false, StrokeStyle = StrokeStyle::SolidStroke);
    // The `origin` defines the line origin point.
    // The `lineSegments` defines the start and end offset of each segment along the line.
    virtual void drawLinesForText(const FloatPoint& origin, float thickness, std::span<const FloatSegment> lineSegments, bool isPrinting, bool doubleLines, StrokeStyle) = 0;
    virtual void drawDotsForDocumentMarker(const FloatRect&, DocumentMarkerLineStyle) = 0;

    WEBCORE_EXPORT virtual void drawFreeformGradient(FreeformGradient&, const FloatRect& destination);
    WEBCORE_EXPORT virtual void drawMeshGradient(MeshGradient&, const FloatRect& destination);

    // Transparency Layers

    WEBCORE_EXPORT virtual void beginTransparencyLayer(float opacity);
    WEBCORE_EXPORT virtual void beginTransparencyLayer(CompositeOperator, BlendMode = BlendMode::Normal);
    WEBCORE_EXPORT virtual void endTransparencyLayer();
    bool isInTransparencyLayer() const { return (m_transparencyLayerCount > 0); }

    // Focus Rings

    virtual void drawFocusRing(const Path&, float outlineWidth, const Color&, float zoomFactor) = 0;
    virtual void drawFocusRing(const Vector<FloatRect>&, float outlineWidth, const Color&, float zoomFactor) = 0;

    // Transforms

    void scale(float s) { scale({ s, s }); }
    virtual void scale(const FloatSize&) = 0;
    virtual void rotate(float angleInRadians) = 0;
    void translate(const FloatSize& size) { translate(size.width(), size.height()); }
    void translate(const FloatPoint& p) { translate(p.x(), p.y()); }
    virtual void translate(float x, float y) = 0;

    virtual void concatCTM(const AffineTransform&) = 0;
    virtual void setCTM(const AffineTransform&) = 0;

    enum IncludeDeviceScale { DefinitelyIncludeDeviceScale, PossiblyIncludeDeviceScale };
    virtual AffineTransform getCTM(IncludeDeviceScale = PossiblyIncludeDeviceScale) const = 0;

    // This function applies the device scale factor to the context, making the context capable of
    // acting as a base-level context for a HiDPI environment.
    virtual void applyDeviceScaleFactor(float factor) { scale(factor); }
    WEBCORE_EXPORT FloatSize scaleFactor() const;
    WEBCORE_EXPORT FloatSize scaleFactorForDrawing(const FloatRect& destRect, const FloatRect& srcRect) const;

    // PDF, printing and snapshotting
    virtual void beginPage(const FloatRect&) { }
    virtual void endPage() { }

    // Links

    virtual void setURLForRect(const URL&, const FloatRect&) { }

    virtual void setDestinationForRect(const String&, const FloatRect&) { }
    virtual void addDestinationAtPoint(const String&, const FloatPoint&) { }

    virtual bool supportsInternalLinks() const { return false; }

    // Splits the run at its bidi level boundaries and returns the pieces in visual (left to right) order, each in its resolved direction,
    // which is how drawBidiText paints it.
    static Vector<TextRun> visuallyOrderedSubruns(const TextRun&);

    // Contentful Paint Detection

    void setContentfulPaintDetected() { m_contentfulPaintDetected = true; }
    bool contentfulPaintDetected() const { return m_contentfulPaintDetected; }

    // FIXME: Nothing in this section belongs here, and should be moved elsewhere.
#if OS(WINDOWS)
    HDC getWindowsContext(const IntRect&, bool supportAlphaBlend); // The passed in rect is used to create a bitmap for compositing inside transparency layers.
    void releaseWindowsContext(HDC, const IntRect&, bool supportAlphaBlend); // The passed in HDC should be the one handed back by getWindowsContext.
#endif

protected:
    // Returns the interpolation quality a draw operation should use. InterpolationQuality::Default
    // in the options means the context image interpolation quality is used.
    InterpolationQuality imageInterpolationQualityForOptions(RasterDrawingOptions options) const
    {
        if (options.interpolationQuality() == InterpolationQuality::Default)
            return imageInterpolationQuality();
        return options.interpolationQuality();
    }

    WEBCORE_EXPORT RefPtr<NativeImage> nativeImageForDrawing(ImageBuffer&);
    WEBCORE_EXPORT void fillEllipseAsPath(const FloatRect&);
    WEBCORE_EXPORT void strokeEllipseAsPath(const FloatRect&);

    FloatRect computeLineBoundsAndAntialiasingModeForText(const FloatRect&, bool printing, Color&);

    NODELETE WEBCORE_EXPORT float dashedLineCornerWidthForStrokeWidth(float) const;
    NODELETE WEBCORE_EXPORT float dashedLinePatternWidthForStrokeWidth(float) const;
    NODELETE WEBCORE_EXPORT float dashedLinePatternOffsetForPatternAndStrokeWidth(float patternWidth, float strokeWidth) const;
    WEBCORE_EXPORT Vector<FloatPoint> centerLineAndCutOffCorners(bool isVerticalLine, float cornerWidth, FloatPoint point1, FloatPoint point2) const;

    struct RectsAndStrokeColor {
#if USE(CG)
        Vector<CGRect, 4> rects;
#else
        Vector<FloatRect, 4> rects;
#endif
        Color strokeColor;
    };
    WEBCORE_EXPORT RectsAndStrokeColor computeRectsAndStrokeColorForLinesForText(const FloatPoint& origin, float thickness, std::span<const FloatSegment>, bool isPrinting, bool doubleLines, StrokeStyle);

    // A subclass whose own copy of the state can change without m_state (GraphicsContextCG, while a Swift receiver draws with
    // its renderer) marks m_state stale; then the first read or change of it brings it up to date.
    void ensureStateIsCurrent() const
    {
        if (m_stateIsStale) [[unlikely]]
            const_cast<GraphicsContext&>(*this).updateStaleState();
    }
    virtual void updateStaleState() { m_stateIsStale = false; }
    // After a setter has changed m_state: a stale m_state may have held the new value already, so the change is applied
    // regardless. Setters whose change can't be applied again unchanged (a gradient or a pattern over the brush's color; a
    // shadow or a style, which share CG's style; a float, as -0 equals 0) bring m_state up to date first instead.
    void didChangeProperty(GraphicsContextState::Change change)
    {
        if (m_stateIsStale) [[unlikely]]
            m_state.markChanged(change);
        didUpdateState(m_state);
    }

    // Whether the innermost saved state was saved for the purpose. A restore for another purpose is ignored,
    // since the platform context did not save its state for the innermost saved state.
    bool canRestore(GraphicsContextState::Purpose purpose) const { return !m_stack.isEmpty() && m_state.purpose() == purpose; }

    GraphicsContextState m_state;
    bool m_stateIsStale { false };
private:
    Vector<GraphicsContextState, 1> m_stack;

    unsigned m_transparencyLayerCount { 0 };
    const IsDeferred m_isDeferred : 1; // NOLINT
    bool m_contentfulPaintDetected : 1 { false };
    friend class DrawGlyphsRecorder; // To access drawGlyphsImmediate.
};

// A GraphicsContext that C++ lends to Swift for the duration of a call. Swift cannot import
// GraphicsContext, which is neither copyable nor movable, so it calls the members it needs here.
// Made from a reference, so it is never null; operator* is the context.
class LentGraphicsContext {
public:
    explicit LentGraphicsContext(GraphicsContext& context LIFETIME_BOUND)
        : m_context(&context)
    {
    }

    SWIFT_UNAVAILABLE_IN_SWIFT GraphicsContext& operator*() const LIFETIME_BOUND
    {
        return *static_cast<GraphicsContext*>(m_context);
    }

    bool paintingDisabled() const { return (**this).paintingDisabled(); }
    bool performingPaintInvalidation() const { return (**this).performingPaintInvalidation(); }
    bool invalidatingControlTints() const { return (**this).invalidatingControlTints(); }
    bool detectingContentfulPaint() const { return (**this).detectingContentfulPaint(); }
    bool contentfulPaintDetected() const { return (**this).contentfulPaintDetected(); }
    bool shouldSubpixelQuantizeFonts() const { return (**this).shouldSubpixelQuantizeFonts(); }
    void setShouldSubpixelQuantizeFonts(bool value) const { (**this).setShouldSubpixelQuantizeFonts(value); }
    float alpha() const { return (**this).alpha(); }
    void setAlpha(float alpha) const { (**this).setAlpha(alpha); }
    CompositeOperator compositeOperation() const { return (**this).compositeOperation(); }
    void setCompositeOperation(CompositeOperator operation, BlendMode blendMode) const { (**this).setCompositeOperation(operation, blendMode); }
    void save() const { (**this).save(); }
    void restore() const { (**this).restore(); }
    void clip(FloatRect rect) const { (**this).clip(rect); }
    void translate(FloatSize size) const { (**this).translate(size); }
    void concatCTM(const AffineTransform& transform) const { (**this).concatCTM(transform); }
    void setCTM(const AffineTransform& transform) const { (**this).setCTM(transform); }
    void saveTransform() const { (**this).saveTransform(); }
    bool restoreTransform() const { return (**this).restoreTransform(); }
    AffineTransform getCTM() const { return (**this).getCTM(); }
    void beginTransparencyLayer(float opacity) const { (**this).beginTransparencyLayer(opacity); }
    void endTransparencyLayer() const { (**this).endTransparencyLayer(); }
    AffineTransform getCTMIncludingDeviceScale() const { return (**this).getCTM(GraphicsContext::DefinitelyIncludeDeviceScale); }
#if USE(CG)
    CGContextRef platformContext() const CF_RETURNS_NOT_RETAINED { return (**this).platformContext(); }
#endif
    ColorSpace colorSpace() const { return (**this).colorSpace(); }
    WindRule fillRule() const { return (**this).fillRule(); }
    void setFillRule(WindRule rule) const { (**this).setFillRule(rule); }
    void setFillColor(const Color& color) const { (**this).setFillColor(color); }
    void scale(float scale) const { (**this).scale(scale); }
    void scale(FloatSize scale) const { (**this).scale(scale); }
    void translate(float x, float y) const { (**this).translate(x, y); }
    void fillRect(FloatRect rect) const { (**this).fillRect(rect); }
    void fillRect(const FloatRect& rect, const Color& color) const { (**this).fillRect(rect, color); }
    void fillPath(const Path& path) const { (**this).fillPath(path); }
    void drawPath(const Path& path) const { (**this).drawPath(path); }
    void fillEllipse(const FloatRect& ellipse) const { (**this).fillEllipse(ellipse); }
    void drawSystemImage(SystemImage& image, FloatRect destinationRect) const { (**this).drawSystemImage(image, destinationRect); }
    IntRect clipBounds() const { return (**this).clipBounds(); }
    void fillRoundedRect(const FloatRoundedRect& rect, const Color& color) const { (**this).fillRoundedRect(rect, color); }
    void clipRoundedRect(const FloatRoundedRect& rect) const { (**this).clipRoundedRect(rect); }
    void clipPath(const Path& path, WindRule rule = WindRule::EvenOdd) const { (**this).clipPath(path, rule); }
    void clipOut(const Path& path) const { (**this).clipOut(path); }
    void strokePath(const Path& path) const { (**this).strokePath(path); }
    WEBCORE_EXPORT FloatRect shrinkRectByOneDevicePixel(const FloatRect&, float devicePixelRatio) const;
    void strokeRect(FloatRect rect, float lineWidth) const { (**this).strokeRect(rect, lineWidth); }
    void setStrokeColor(const Color& color) const { (**this).setStrokeColor(color); }
    // FIXME: (rdar://155050719) Swift cannot construct a Gradient::Data, so it strokes and fills with sRGB gradients made here.
    void setStrokeConicGradient(FloatPoint center, float angleRadians, GradientColorStops stops) const
    {
        (**this).setStrokeGradient(Gradient::create(Gradient::ConicData { center, angleRadians }, { ColorInterpolationMethod::SRGB { }, AlphaPremultiplication::Unpremultiplied }, GradientSpreadMethod::Pad, WTF::move(stops)));
    }
    void setFillLinearGradient(FloatPoint start, FloatPoint end, GradientColorStops stops) const
    {
        (**this).setFillGradient(Gradient::create(Gradient::LinearData { start, end }, { ColorInterpolationMethod::SRGB { }, AlphaPremultiplication::Unpremultiplied }, GradientSpreadMethod::Pad, WTF::move(stops)));
    }
    void setStrokeThickness(float thickness) const { (**this).setStrokeThickness(thickness); }
    void setStrokeStyle(StrokeStyle style) const { (**this).setStrokeStyle(style); }
    void setDropShadow(FloatSize offset, float radius, const Color& color) const { (**this).setDropShadow({ offset, radius, color, ShadowRadiusMode::Default }); }
    void drawFocusRing(const Path& path, float outlineWidth, const Color& color, float zoomFactor) const { (**this).drawFocusRing(path, outlineWidth, color, zoomFactor); }
    // FIXME: (rdar://N) Swift does not import GraphicsContext.
    bool hasPlatformContext() const { return (**this).hasPlatformContext(); }
    // FIXME: (rdar://N) A C++ member taking a lent view imports into Swift as unsafe.
    void drawPlatformControl(PlatformControl&, FloatRoundedRect borderRect, float deviceScaleFactor, ControlStyle) const;
    void drawControlPart(ControlPart&, FloatRoundedRect borderRect, float deviceScaleFactor, const ControlStyle&) const;

private:
    LentGraphicsContextTarget* m_context;
} SWIFT_VIEW;

} // namespace WebCore

#include <WebCore/GraphicsContextStateSaver.h>
