/*
 * Copyright (C) 2020-2026 Apple Inc. All rights reserved.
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
#include "ColorSerialization.h"

#include "CSSValuesSwiftTypes.h"
#include "Color.h"
#include "ColorInterpolationMethod.h"
#include "WebCore-Swift.h"
#include <type_traits>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

// FIXME: Remove C++ Color::callOnUnderlyingType dispatch and WTF::String return wrapper once Swift imports WebCore::Color and WTF::StringBuilder directly.
static String serializeColor(const Color& color, CSSValuesColorSerializeMode mode)
{
    StringBuilder builder;
    bool useColorFunction = color.usesColorFunctionSerialization();
    color.callOnUnderlyingType([&](auto underlyingColor) {
        if constexpr (std::is_same_v<decltype(underlyingColor), SRGBA<uint8_t>>) {
            auto [red, green, blue, alpha] = underlyingColor.resolved();
            cssValuesRunColorSerialize(builder, mode, true, ColorSpaceName::SRGB, useColorFunction, { static_cast<float>(red), static_cast<float>(green), static_cast<float>(blue), static_cast<float>(alpha) });
        } else
            cssValuesRunColorSerialize(builder, mode, false, colorSpaceFor(underlyingColor), useColorFunction, asColorComponents(underlyingColor.unresolved()));
    });
    return builder.toString();
}

String serializationForCSS(const Color& color)
{
    return serializeColor(color, CSSValuesColorSerializeMode::CSS);
}

String serializationForHTML(const Color& color)
{
    return serializeColor(color, CSSValuesColorSerializeMode::HTML);
}

String serializationForRenderTreeAsText(const Color& color)
{
    return serializeColor(color, CSSValuesColorSerializeMode::RenderTreeAsText);
}

ASCIILiteral serialization(ColorSpaceName colorSpace)
{
    return serializationForCSS(colorInterpolationSpaceForColorSpace(colorSpace));
}

}
