// Copyright (C) 1999 Antti Koivisto (koivisto@kde.org)
// Copyright (C) 2004-2023 Apple Inc. All rights reserved.
// Copyright (C) 2011 Adobe Systems Incorporated. All rights reserved.
// Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Library General Public
// License as published by the Free Software Foundation; either
// version 2 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Library General Public License for more details.
//
// You should have received a copy of the GNU Library General Public License
// along with this library; see the file COPYING.LIB.  If not, write to
// the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
// Boston, MA 02110-1301, USA.
//
// Copyright (C) 2025-2026 Samuel Weinig <sam@webkit.org>
// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

// MARK: - Private Enum Raw Constants

private enum ContainBit {
    static let size: UInt8 = 1 << 0
    static let inlineSize: UInt8 = 1 << 1
    static let style: UInt8 = 1 << 3
}

private enum OutlineStyleRaw {
    static let auto: UInt8 = 0
    static let none: UInt8 = 1
}

private enum UserSelectRaw {
    static let none: UInt8 = 0
}

private enum TextOrientationRaw {
    static let mixed: UInt8 = 0
    static let upright: UInt8 = 1
    static let sideways: UInt8 = 2
}

private enum FontAndGlyphOrientationPacked {
    static let horizontalMixed: UInt8 = 0
    static let verticalMixed: UInt8 = 1
    static let verticalUpright: UInt8 = 3
}

private enum ViewportDimensionRaw {
    static let height: UInt8 = 0
    static let width: UInt8 = 1
    static let max: UInt8 = 2
    static let min: UInt8 = 3
    static let inlineAxis: UInt8 = 4
    static let blockAxis: UInt8 = 5
}

// MARK: - Computed Style Used-Value Conversions

@_expose(Cxx)
func styleUsedContain(
    _ containBits: UInt8,
    _ hasSizeContainer: Bool,
    _ hasInlineSizeContainer: Bool
) -> UInt8 {
    var result = containBits
    if hasSizeContainer {
        result |= ContainBit.style | ContainBit.size
    } else if hasInlineSizeContainer {
        result |= ContainBit.style | ContainBit.inlineSize
    }
    return result
}

@_expose(Cxx)
func styleUsedUserSelect(_ effectiveInert: Bool, _ rawUsedUserSelect: UInt8) -> UInt8 {
    effectiveInert ? UserSelectRaw.none : rawUsedUserSelect
}

@_expose(Cxx)
func styleEffectiveColumnRuleWidth(_ isVisibleBorderStyle: Bool, _ columnRuleWidth: Float) -> Float {
    isVisibleBorderStyle ? columnRuleWidth : 0.0
}

@_expose(Cxx)
func styleEffectiveOutlineWidth(
    _ outlineStyleRaw: UInt8,
    _ outlineWidth: Float,
    _ platformFocusRingWidth: Float
) -> Float {
    switch outlineStyleRaw {
    case OutlineStyleRaw.none:
        return 0.0
    case OutlineStyleRaw.auto:
        return platformFocusRingWidth
    default:
        return outlineWidth
    }
}

// MARK: - Computed Style Base Helpers

// Bit 0 is FontOrientation (0 = Horizontal, 1 = Vertical); bit 1 is NonCJKGlyphOrientation (0 = Mixed, 1 = Upright).
@_expose(Cxx)
func styleFontAndGlyphOrientation(_ isVerticalTypographic: Bool, _ textOrientationRaw: UInt8) -> UInt8 {
    guard isVerticalTypographic else {
        return FontAndGlyphOrientationPacked.horizontalMixed
    }
    switch textOrientationRaw {
    case TextOrientationRaw.mixed:
        return FontAndGlyphOrientationPacked.verticalMixed
    case TextOrientationRaw.upright:
        return FontAndGlyphOrientationPacked.verticalUpright
    case TextOrientationRaw.sideways:
        return FontAndGlyphOrientationPacked.horizontalMixed
    default:
        assertionFailure()
        return FontAndGlyphOrientationPacked.horizontalMixed
    }
}

@_expose(Cxx)
func styleEffectiveSpecifiedZoom(_ specifiedZoom: Float, _ minEffective: Float) -> Float {
    specifiedZoom < minEffective ? 1.0 : specifiedZoom
}

@_expose(Cxx)
func styleUsedZoomFromAnimation(
    _ effectiveSpecifiedZoom: Float,
    _ currentSpecifiedZoom: Float,
    _ currentUsedZoom: Float,
    _ minEffective: Float,
    _ maxEffective: Float
) -> Float {
    let parentUsedZoom = currentSpecifiedZoom < minEffective ? 1.0 : (currentUsedZoom / currentSpecifiedZoom)
    let nextUsedZoom = parentUsedZoom * effectiveSpecifiedZoom
    if nextUsedZoom < minEffective {
        return minEffective
    }
    if nextUsedZoom > maxEffective {
        return maxEffective
    }
    return nextUsedZoom
}

// MARK: - Length Conversion Zoom & Viewport Scale Helpers

@_expose(Cxx)
func styleUnzoomFontMetric(_ metric: Double, _ usedZoomFactor: Double) -> Double {
    usedZoomFactor > 0.0 ? metric / usedZoomFactor : metric
}

@_expose(Cxx)
func styleResolveViewportUnitScale(
    _ dimensionRaw: UInt8,
    _ viewportWidth: Double,
    _ viewportHeight: Double,
    _ hasRenderView: Bool,
    _ logicalAxisSize: Double,
    _ effectiveZoomFactor: Double
) -> Double {
    guard hasRenderView else {
        return (dimensionRaw == ViewportDimensionRaw.max || dimensionRaw == ViewportDimensionRaw.min) ? 1.0 : 0.0
    }
    let axisSize: Double
    switch dimensionRaw {
    case ViewportDimensionRaw.height:
        axisSize = viewportHeight
    case ViewportDimensionRaw.width:
        axisSize = viewportWidth
    case ViewportDimensionRaw.max:
        axisSize = viewportWidth < viewportHeight ? viewportHeight : viewportWidth
    case ViewportDimensionRaw.min:
        axisSize = viewportHeight < viewportWidth ? viewportHeight : viewportWidth
    case ViewportDimensionRaw.inlineAxis, ViewportDimensionRaw.blockAxis:
        axisSize = logicalAxisSize
    default:
        axisSize = 0.0
    }
    return axisSize / 100.0 / effectiveZoomFactor
}

@_expose(Cxx)
func styleResolveContainerUnitScale(
    _ widthOrHeight: Double,
    _ isFontSizeProperty: Bool,
    _ effectiveZoomFactor: Double
) -> Double {
    let adjusted = isFontSizeProperty ? widthOrHeight : (widthOrHeight / effectiveZoomFactor)
    return adjusted / 100.0
}
