/*
 * Copyright (C) 2015 Apple Inc. All rights reserved.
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
#include "RenderAttachment.h"

#if ENABLE(ATTACHMENT_ELEMENT)

#include "ContainerNodeInlines.h"
#include "FloatRect.h"
#include "FloatRoundedRect.h"
#include "FrameSelection.h"
#include "HTMLAttachmentElement.h"
#include "NaturalDimensions.h"
#include "RenderBoxInlines.h"
#include "RenderChildIterator.h"
#include "RenderObjectInlines.h"
#include "RenderTheme.h"
#include "StyleComputedStyle+SettersInlines.h"
#include <wtf/TZoneMallocInlines.h>
#include <wtf/URL.h>

namespace WebCore {

using namespace HTMLNames;

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderAttachment);

RenderAttachment::RenderAttachment(HTMLAttachmentElement& element, UniqueRef<Style::ComputedStyle>&& style)
    : RenderReplaced(Type::Attachment, element, WTF::move(style), LayoutSize())
    , m_isWideLayout(element.isWideLayout())
{
    ASSERT(isRenderAttachment());
#if ENABLE(SERVICE_CONTROLS)
    m_hasShadowControls = element.isImageMenuEnabled();
#endif
}

RenderAttachment::~RenderAttachment() = default;

NODELETE HTMLAttachmentElement& RenderAttachment::attachmentElement() const
{
    return downcast<HTMLAttachmentElement>(nodeForNonAnonymous());
}

void RenderAttachment::paintReplaced(PaintInfo& paintInfo, const LayoutPoint& offset)
{
    renderAttachmentPaintReplaced(*this, paintInfo, offset);
}

void RenderAttachment::layoutShadowContent(const LayoutSize& size)
{
    for (CheckedRef renderBox : childrenOfType<RenderBox>(*this)) {
        CheckedRef style = renderBox->mutableStyle();
        style->setHeight(Style::PreferredSize::Fixed { size.height() });
        style->setWidth(Style::PreferredSize::Fixed { size.width() });
        renderBox->setNeedsLayout(MarkingBehavior::OnlyThis);
        renderBox->layout();
    }
}

void RenderAttachment::paintWideLayoutShadow(RenderElement& wideLayoutShadowRenderer, NOESCAPE PaintInfoView paintInfo, LayoutPoint offset) const
{
    auto shadowPaintInfo = *paintInfo;
    shadowPaintInfo.updateSubtreePaintRootForChildren(this);
    for (PaintPhase phase : { PaintPhase::BlockBackground, PaintPhase::ChildBlockBackgrounds, PaintPhase::Float, PaintPhase::Foreground, PaintPhase::Outline }) {
        shadowPaintInfo.phase = phase;
        wideLayoutShadowRenderer.paint(shadowPaintInfo, offset);
    }
}

} // namespace WebCore

#endif
