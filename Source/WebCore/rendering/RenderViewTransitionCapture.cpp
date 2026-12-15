/*
 * Copyright (C) 2024 Apple Inc. All rights reserved.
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
#include "RenderViewTransitionCapture.h"

#include "ImageQualityController.h"
#include "PaintInfo.h"
#include "RenderBoxInlines.h"
#include "RenderLayer.h"
#include "RenderObjectInlines.h"
#include "StyleContain.h"
#include "StyleObjectViewBox.h"
#include <wtf/HexNumber.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderViewTransitionCapture);

RenderViewTransitionCapture::RenderViewTransitionCapture(Type type, Document& document, UniqueRef<Style::ComputedStyle>&& style, bool isRootElement)
    : RenderReplaced(type, document, WTF::move(style), { }, ReplacedFlag::IsViewTransitionCapture)
    , m_isRootElementCapture(isRootElement)
{
}

RenderViewTransitionCapture::~RenderViewTransitionCapture() = default;

RefPtr<ImageBuffer> RenderViewTransitionCapture::image()
{
    if (!style().objectViewBox().isNone())
        return nullptr;
    return m_oldImage;
}

void RenderViewTransitionCapture::setImage(RefPtr<ImageBuffer> oldImage)
{
    m_oldImage = oldImage;
    if (hasLayer())
        protect(layer())->contentChanged(ContentChangeType::Image);
    if (parent())
        repaint();
}

RefPtr<NativeImage> RenderViewTransitionCapture::displayOnlyImage() const
{
    // FIXME: An object-view-box needs a source sub-rect, which GraphicsLayer cannot express, so such
    // a capture is painted, and shows nothing.
    if (!style().objectViewBox().isNone())
        return nullptr;
    return m_oldDisplayOnlyImage;
}

void RenderViewTransitionCapture::setDisplayOnlyImage(RefPtr<NativeImage>&& oldImage)
{
    if (m_oldDisplayOnlyImage == oldImage)
        return;

    m_oldDisplayOnlyImage = WTF::move(oldImage);
    if (hasLayer())
        protect(layer())->contentChanged(ContentChangeType::Image);
    if (parent())
        repaint();
}

void RenderViewTransitionCapture::paintReplaced(PaintInfo& paintInfo, const LayoutPoint& paintOffset)
{
    paintReplacedBody(LentGraphicsContext { paintInfo.context() }, paintOffset);
}

bool RenderViewTransitionCapture::hasNoObjectViewBox() const
{
    return style().objectViewBox().isNone();
}

bool RenderViewTransitionCapture::hasPaintContainment() const
{
    return style().usedContain().contains(Style::ContainValue::Paint);
}

std::optional<FloatSize> RenderViewTransitionCapture::oldImageLogicalSize() const
{
    if (!m_oldImage)
        return std::nullopt;
    return FloatSize(m_oldImage->logicalSize());
}

void RenderViewTransitionCapture::drawOldImageBuffer(NOESCAPE LentGraphicsContext context, FloatRect dstRect, FloatRect srcRect) const
{
    RefPtr oldImage = m_oldImage;
    if (!oldImage)
        return;

    InterpolationQualityMaintainer interpolationMaintainer(*context, ImageQualityController::interpolationQualityFromStyle(style()));
    (*context).drawImageBuffer(*oldImage, dstRect, srcRect, { (*context).compositeOperation() });
}

void RenderViewTransitionCapture::styleDidChange(Style::Difference diff, const Style::ComputedStyle* oldStyle)
{
    RenderReplaced::styleDidChange(diff, oldStyle);

    if (oldStyle && (oldStyle->visibility() != style().visibility() || oldStyle->isForceHidden() != style().isForceHidden()) && hasLayer())
        layer()->setNeedsCompositingLayerConnection();
}

Node* RenderViewTransitionCapture::nodeForHitTest() const
{
    // The view transition pseudo-elements should hit-test to their originating element (the document element).
    return document().documentElement();
}

String RenderViewTransitionCapture::debugDescription() const
{
    StringBuilder builder;

    builder.append(renderName(), " 0x"_s, hex(reinterpret_cast<uintptr_t>(this), Lowercase));

    builder.append(" ::view-transition-"_s, style().pseudoElementType() == PseudoElementType::ViewTransitionNew ? "new("_s : "old("_s);
    builder.append(style().pseudoElementNameArgument(), ')');
    return builder.toString();
}

} // namespace WebCore
