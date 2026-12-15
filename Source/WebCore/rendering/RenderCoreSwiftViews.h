/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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

#include <WebCore/AffineTransform.h>
#include <WebCore/FloatPoint.h>
#include <WebCore/FloatQuad.h>
#include <WebCore/HitTestLocation.h>
#include <WebCore/IntRect.h>
#include <WebCore/LayoutRect.h>
#include <WebCore/LayoutSize.h>
#include <WebCore/LayoutUnit.h>
#include <WebCore/LocalFrameViewInlines.h>
#include <WebCore/LocalFrameViewLayoutContext.h>
#include <WebCore/RenderBox.h>
#include <WebCore/RenderLayer.h>
#include <WebCore/RenderLayerScrollableArea.h>
#include <WebCore/RenderLayerStyleInlines.h>
#include <WebCore/RenderView.h>
#include <WebCore/TransformState.h>
#include <WebCore/TransformationMatrix.h>
#include <span>
#include <wtf/SwiftBridging.h>
#include <wtf/text/TextStream.h>
#include <wtf/text/WTFString.h>

namespace WebCore {

class RenderLayer;
class RenderObject;

// FIXME: Drop TransformStateView and TextStreamView when WebKit's C++ callers of
// TransformState and TextStream move to Swift.
class SWIFT_VIEW TransformStateView {
public:
    TransformStateView() = delete;
    explicit TransformStateView(TransformState& state LIFETIME_BOUND)
        : m_state(&state)
    {
    }

    SWIFT_UNAVAILABLE_IN_SWIFT
    TransformState& operator*() const LIFETIME_BOUND
    {
        return *m_state;
    }

    FloatPoint mappedPoint() const
    {
        return m_state->mappedPoint();
    }

    FloatQuad mappedQuad() const
    {
        return m_state->mappedQuad();
    }

    void move(LayoutUnit x, LayoutUnit y, TransformState::TransformAccumulation accumulate = TransformState::FlattenTransform) const
    {
        m_state->move(x, y, accumulate);
    }

    void move(LayoutSize offset, TransformState::TransformAccumulation accumulate = TransformState::FlattenTransform) const
    {
        m_state->move(offset, accumulate);
    }

    void applyTransform(const AffineTransform& transform, TransformState::TransformAccumulation accumulate = TransformState::FlattenTransform) const
    {
        m_state->applyTransform(transform, accumulate);
    }

    void applyTransform(const TransformationMatrix& matrix, TransformState::TransformAccumulation accumulate = TransformState::FlattenTransform) const
    {
        m_state->applyTransform(matrix, accumulate);
    }

private:
    TransformState* m_state;
};

class SWIFT_VIEW HitTestLocationView {
public:
    HitTestLocationView() = delete;
    explicit HitTestLocationView(const HitTestLocation& location LIFETIME_BOUND)
        : m_location(&location)
    {
    }

    const HitTestLocation& operator*() const LIFETIME_BOUND
    {
        return *m_location;
    }

    LayoutPoint point() const
    {
        return m_location->point();
    }

    bool intersects(const LayoutRect& rect) const
    {
        return m_location->intersects(rect);
    }

private:
    const HitTestLocation* m_location;
};

class SWIFT_VIEW TextStreamView {
public:
    TextStreamView() = delete;
    explicit TextStreamView(WTF::TextStream& stream LIFETIME_BOUND)
        : m_stream(&stream)
    {
    }

    SWIFT_UNAVAILABLE_IN_SWIFT
    WTF::TextStream& operator*() const LIFETIME_BOUND
    {
        return *m_stream;
    }

    void increaseIndent(int amount = 1) const
    {
        m_stream->increaseIndent(amount);
    }

    void decreaseIndent(int amount = 1) const
    {
        m_stream->decreaseIndent(amount);
    }

    void writeIndent() const
    {
        m_stream->writeIndent();
    }

    void appendUTF8([[clang::noescape]] std::span<const uint8_t> characters) const
    {
        m_stream->appendUTF8(characters);
    }

    void writeString(const String& value) const
    {
        *m_stream << value;
    }

    void writeBool(bool value) const
    {
        *m_stream << value;
    }

    void writeInt(int value) const
    {
        *m_stream << value;
    }

    void writeUInt(unsigned value) const
    {
        *m_stream << value;
    }

    void writeUInt64(uint64_t value) const
    {
        *m_stream << static_cast<unsigned long long>(value);
    }

    void writeLayoutUnit(LayoutUnit value) const
    {
        *m_stream << value;
    }

    void writeIntRect(IntRect value) const
    {
        *m_stream << value;
    }

    void writeLayoutRect(LayoutRect value) const
    {
        *m_stream << value;
    }

    void writeRendererAddress(const RenderObject& renderer) const
    {
        *m_stream << static_cast<const void*>(&renderer);
    }

    void writeLayerAddress(const RenderLayer& layer) const
    {
        *m_stream << static_cast<const void*>(&layer);
    }

private:
    WTF::TextStream* m_stream;
};

inline const RenderView* RenderObject::asRenderView() const
{
    return dynamicDowncast<RenderView>(*this);
}

inline const RenderBlock* RenderObject::asRenderBlock() const
{
    return dynamicDowncast<RenderBlock>(*this);
}

inline bool renderLayerHasTransform(const RenderLayer& layer)
{
    return layer.transform();
}

inline bool RenderBoxModelObject::isPaintOffsetCacheEnabled() const
{
    return view().frameView().layoutContext().isPaintOffsetCacheEnabled();
}

inline LayoutSize RenderBoxModelObject::layerOffsetForInFlowPosition() const
{
    auto* layer = this->layer();
    return layer ? layer->offsetForInFlowPosition() : LayoutSize { };
}

inline FloatRect RenderBoxModelObject::localToContainerBoundingBox(const RenderObject& renderer, LayoutRect rect, const RenderBox* container, OptionSet<MapCoordinatesMode> mode)
{
    return renderer.localToContainerQuad(FloatRect(rect), container, mode).boundingBox();
}

ALWAYS_INLINE bool isSameLayerModelContainer(const RenderLayerModelObject* container, const RenderObject* other)
{
    return container == other;
}

ALWAYS_INLINE LayoutSize RenderObject::layoutDelta() const
{
    return view().frameView().layoutContext().layoutDelta();
}

ALWAYS_INLINE uint16_t RenderBox::boxStyleFlags() const
{
    const auto& s = style();
    return ((!s.logicalLeft().isAuto() && !s.logicalRight().isAuto()) ? 1 : 0)
        | ((!s.logicalTop().isAuto() && !s.logicalBottom().isAuto()) ? 2 : 0)
        | (s.aspectRatio().hasRatio() ? 4 : 0)
        | (s.aspectRatio().isRatio() ? 8 : 0)
        | ((s.paddingStart().isPercentOrCalculated() || s.paddingEnd().isPercentOrCalculated()) ? 16 : 0)
        | (s.marqueeBehavior() != MarqueeBehavior::None ? 32 : 0)
        | ((s.pseudoElementType() == PseudoElementType::FirstLetter && s.initialLetter().drop() > 0) ? 64 : 0);
}

inline ScrollPosition RenderBox::layerScrollPositionForSwift() const
{
    auto* layer = this->layer();
    auto* scrollableArea = layer ? layer->scrollableArea() : nullptr;
    return scrollableArea ? scrollableArea->scrollPosition() : ScrollPosition { };
}

inline LayoutSize RenderBox::layerSizeForOverflowClipForSwift() const
{
    auto* layer = this->layer();
    return layer ? layer->rect().size() : LayoutSize { };
}

inline bool RenderBox::layerUsesCompositedScrollingForSwift() const
{
    auto* layer = this->layer();
    return layer && layer->usesCompositedScrolling();
}

ALWAYS_INLINE bool RenderBox::layerHasOverlayScrollbarsForSwift() const
{
    auto* layer = this->layer();
    return layer && layer->hasOverlayScrollbars();
}

inline int RenderBox::layerVerticalScrollbarWidthForSwift() const
{
    auto* layer = this->layer();
    auto* scrollableArea = layer ? layer->scrollableArea() : nullptr;
    return scrollableArea ? scrollableArea->verticalScrollbarWidth(OverlayScrollbarSizeRelevancy::IgnoreOverlayScrollbarSize, isHorizontalWritingMode()) : 0;
}

inline int RenderBox::layerHorizontalScrollbarHeightForSwift() const
{
    auto* layer = this->layer();
    auto* scrollableArea = layer ? layer->scrollableArea() : nullptr;
    return scrollableArea ? scrollableArea->horizontalScrollbarHeight(OverlayScrollbarSizeRelevancy::IgnoreOverlayScrollbarSize, isHorizontalWritingMode()) : 0;
}

} // namespace WebCore
