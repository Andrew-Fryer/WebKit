// Copyright (C) 2023 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_APPLE_PAY

internal import CoreGraphics
internal import Foundation
internal import WebCore_Private.Core.ApplePayButtonPart
internal import WebCore_Private.Core.CGRendererSwiftBridge
internal import WebCore_Private.Core.ControlStyle
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatRoundedRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.GraphicsContext

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func applePayButtonCocoaDraw(
    _ owningPart: borrowing WebCore.ApplePayButtonPart,
    _ context: WebCore.LentGraphicsContext,
    _ borderRect: WebCore.FloatRoundedRect
) {
    let largestCornerRadius = max(
        borderRect.topLeftCorner().size().maxDimension(),
        borderRect.topRightCorner().size().maxDimension(),
        borderRect.bottomLeftCorner().size().maxDimension(),
        borderRect.bottomRightCorner().size().maxDimension()
    )
    guard let platformContext = context.platformContext() else {
        return
    }
    let rect = CGRendererRoundedRectOf(borderRect).cgRect
    let locale: Swift.String? = owningPart.locale().createNSString().get()
    drawApplePayButton(
        platformContext,
        rect,
        CGFloat(largestCornerRadius),
        owningPart.buttonType().rawValue,
        owningPart.buttonStyle().rawValue,
        locale.map { $0 as CFString }
    )
}

/// Draws PassKit's Apple Pay button of the ApplePayButtonType and ApplePayButtonStyle, in the locale, in the rect of a
/// flipped context, with the largest radius of its corners.
func drawApplePayButton(
    _ context: CGContext,
    _ rect: CGRect,
    _ largestCornerRadius: CGFloat,
    _ buttonType: UInt8,
    _ buttonStyle: UInt8,
    _ locale: CFString?
) {
    // Each value the enums have, without a default, so that a new value has to be added.
    switch WebCore.ApplePayButtonType(rawValue: buttonType) {
    case .Plain, .Buy, .SetUp, .Donate, .CheckOut, .Book, .Subscribe:
        break
    #if ENABLE_APPLE_PAY_NEW_BUTTON_TYPES
    case .Reload, .AddMoney, .TopUp, .Order, .Rent, .Support, .Contribute, .Tip:
        break
    #endif
    case nil:
        return
    @unknown default:
        return
    }
    switch WebCore.ApplePayButtonStyle(rawValue: buttonStyle) {
    case .White, .WhiteOutline, .Black:
        break
    case nil:
        return
    @unknown default:
        return
    }
    context.saveGState()
    context.setShouldSmoothFonts(true)
    context.scaleBy(x: 1, y: -1)
    // Currently requires the identity matrix <rdar://187966773>.
    context.textMatrix = .identity
    CGRendererDrawPassKitApplePayButton(
        context,
        CGRect(x: rect.origin.x, y: -rect.maxY, width: rect.size.width, height: rect.size.height),
        largestCornerRadius,
        buttonType,
        buttonStyle,
        locale
    )
    context.restoreGState()
}

#endif
