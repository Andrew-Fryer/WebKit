/*
 * Copyright (C) 2024 Samuel Weinig <sam@webkit.org>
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
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "CSSPrimitiveNumericTypes+ComputedStyleDependencies.h"

#include "CSSPropertyNames.h"
#include "CSSValuesSwiftTypes.h"
#include "ComputedStyleDependencies.h"
#include "WebCore-Swift.h"

namespace WebCore::CSS {

// MARK: - Computed Style Dependencies

// FIXME: Move ComputedStyleDependenciesCollector<LengthUnit> to Swift once Swift supports C++ template specializations and WTF::Vector& mutations directly.
void ComputedStyleDependenciesCollector<LengthUnit>::operator()(ComputedStyleDependencies& dependencies, LengthUnit lengthUnit)
{
    auto bits = WebCore::cssLengthUnitDependencyBits(toCSSUnitType(lengthUnit));
    if (bits & (1 << 0))
        dependencies.properties.appendIfNotContains(CSSPropertyID::FontSize);
    if (bits & (1 << 1))
        dependencies.properties.appendIfNotContains(CSSPropertyID::LineHeight);
    if (bits & (1 << 2))
        dependencies.rootProperties.appendIfNotContains(CSSPropertyID::FontSize);
    if (bits & (1 << 3))
        dependencies.rootProperties.appendIfNotContains(CSSPropertyID::LineHeight);
    if (bits & (1 << 4))
        dependencies.containerDimensions = true;
    if (bits & (1 << 5))
        dependencies.viewportDimensions = true;
}

} // namespace WebCore::CSS
