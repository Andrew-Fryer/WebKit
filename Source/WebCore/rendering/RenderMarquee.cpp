/*
 * Copyright (C) 2006, 2007, 2008 Apple Inc. All rights reserved.
 * Copyright (C) 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
 *
 * Portions are Copyright (C) 1998 Netscape Communications Corporation.
 *
 * Other contributors:
 *   Robert O'Callahan <roc+@cs.cmu.edu>
 *   David Baron <dbaron@fas.harvard.edu>
 *   Christian Biesinger <cbiesinger@web.de>
 *   Randall Jesup <rjesup@wgate.com>
 *   Roland Mainz <roland.mainz@informatik.med.uni-giessen.de>
 *   Josh Soref <timeless@mac.com>
 *   Boris Zbarsky <bzbarsky@mit.edu>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA
 *
 * Alternatively, the contents of this file may be used under the terms
 * of either the Mozilla Public License Version 1.1, found at
 * http://www.mozilla.org/MPL/ (the "MPL") or the GNU General Public
 * License Version 2.0, found at http://www.fsf.org/copyleft/gpl.html
 * (the "GPL"), in which case the provisions of the MPL or the GPL are
 * applicable instead of those above.  If you wish to allow use of your
 * version of this file only under the terms of one of those two
 * licenses (the MPL or the GPL) and not to allow others to use your
 * version of this file under the LGPL, indicate your decision by
 * deletingthe provisions above and replace them with the notice and
 * other provisions required by the MPL or the GPL, as the case may be.
 * If you do not delete the provisions above, a recipient may use your
 * version of this file under any of the LGPL, the MPL or the GPL.
 */

#include "config.h"
#include "RenderMarquee.h"

#include "HTMLMarqueeElement.h"
#include "RenderBoxInlines.h"
#include "RenderBoxModelObjectInlines.h"
#include "RenderElementInlines.h"
#include "RenderLayer.h"
#include "RenderLayerScrollableArea.h"
#include "RenderObjectInlines.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StylePrimitiveNumericTypes+Evaluation.h"
#include <wtf/TZoneMallocInlines.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderMarquee);

RenderMarquee::RenderMarquee(RenderLayer* layer)
    : m_layer(*layer)
    , m_timer(*this, &RenderMarquee::timerFired)
{
    ASSERT(layer);
    ASSERT(layer->scrollableArea());
    layer->scrollableArea()->setScrollClamping(ScrollClamping::Unclamped);
}

RenderMarquee::~RenderMarquee()
{
    m_isAlive = false;
}

RenderLayer* RenderMarquee::layerIfAlive() const
{
    if (didBeginCheckedPtrDeletion())
        return nullptr;
    return m_layer.ptr();
}

bool RenderMarquee::isTimerActive() const
{
    if (didBeginCheckedPtrDeletion())
        return false;
    return m_timer.isActive();
}

void RenderMarquee::startTimerRepeatingMilliseconds(int milliseconds)
{
    if (didBeginCheckedPtrDeletion())
        return;
    m_timer.startRepeating(1_ms * milliseconds);
}

void RenderMarquee::stopTimer()
{
    if (didBeginCheckedPtrDeletion())
        return;
    m_timer.stop();
}

int RenderMarquee::marqueeSpeed() const
{
    if (didBeginCheckedPtrDeletion())
        return 0;
    CheckedRef layer = m_layer.get();
    auto result = static_cast<int>(layer->renderer().style().marqueeSpeed().asMilliseconds());
    if (RefPtr marquee = dynamicDowncast<HTMLMarqueeElement>(layer->renderer().element()))
        result = std::max(result, marquee->minimumDelay());
    return result;
}

MarqueeDirection RenderMarquee::styleMarqueeDirection() const
{
    if (didBeginCheckedPtrDeletion())
        return MarqueeDirection::Auto;
    return m_layer.get().renderer().style().marqueeDirection();
}

MarqueeBehavior RenderMarquee::styleMarqueeBehavior() const
{
    if (didBeginCheckedPtrDeletion())
        return MarqueeBehavior::None;
    return m_layer.get().renderer().style().marqueeBehavior();
}

bool RenderMarquee::isMarqueeIncrementNegative() const
{
    if (didBeginCheckedPtrDeletion())
        return false;
    return m_layer.get().renderer().style().marqueeIncrement().isKnownNegative();
}

bool RenderMarquee::isMarqueeIncrementZero() const
{
    if (didBeginCheckedPtrDeletion())
        return true;
    return m_layer.get().renderer().style().marqueeIncrement().isKnownZero();
}

int RenderMarquee::marqueeRepetitionLoops() const
{
    if (didBeginCheckedPtrDeletion())
        return 0;
    return WTF::switchOn(m_layer.get().renderer().style().marqueeRepetition(),
        [&](const Style::WebkitMarqueeRepetition::Integer& finiteCount) {
            return finiteCount.value;
        },
        [&](const CSS::Keyword::Infinite&) {
            return -1;
        }
    );
}

int RenderMarquee::evaluateMarqueeIncrement(int clientSize) const
{
    if (didBeginCheckedPtrDeletion())
        return 0;
    auto& style = m_layer.get().renderer().style();
    return std::abs(Style::evaluate<float>(style.marqueeIncrement(), clientSize, style.usedZoomForLength()));
}

} // namespace WebCore
