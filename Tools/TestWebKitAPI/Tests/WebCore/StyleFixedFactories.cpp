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

#include "config.h"

#include "Helpers/Test.h"
#include <WebCore/StyleMinimumSize.h>
#include <WebCore/StylePadding.h>
#include <WebCore/StylePreferredSize.h>

namespace TestWebKitAPI {

// The sizes are all [0,∞], so no negative value is tried.
static constexpr float fixedValues[] = { 0, 1.5f, 0.25f, 17, 1000000 };

TEST(StyleFixedFactories, PreferredSizeFixedEqualsTemplateConstructor)
{
    for (auto value : fixedValues) {
        EXPECT_TRUE(WebCore::Style::PreferredSize::fixed(value) == WebCore::Style::PreferredSize { WebCore::Style::PreferredSize::Fixed { value } });
        EXPECT_FALSE(WebCore::Style::PreferredSize::fixed(value).isAuto());
    }
    EXPECT_FALSE(WebCore::Style::PreferredSize::fixed(1.5f) == WebCore::Style::PreferredSize::fixed(17));
}

TEST(StyleFixedFactories, MinimumSizeFixedEqualsTemplateConstructor)
{
    for (auto value : fixedValues) {
        EXPECT_TRUE(WebCore::Style::MinimumSize::fixed(value) == WebCore::Style::MinimumSize { WebCore::Style::MinimumSize::Fixed { value } });
        EXPECT_FALSE(WebCore::Style::MinimumSize::fixed(value).isAuto());
    }
    EXPECT_FALSE(WebCore::Style::MinimumSize::fixed(1.5f) == WebCore::Style::MinimumSize::fixed(17));
}

TEST(StyleFixedFactories, PaddingEdgeFixedEqualsTemplateConstructor)
{
    for (auto value : fixedValues) {
        EXPECT_TRUE(WebCore::Style::PaddingEdge::fixed(value) == WebCore::Style::PaddingEdge { WebCore::Style::PaddingEdge::Dimension { value } });
        EXPECT_FALSE(WebCore::Style::PaddingEdge::fixed(value) == WebCore::Style::PaddingEdge::fixed(value + 1));
    }
}

} // namespace TestWebKitAPI
