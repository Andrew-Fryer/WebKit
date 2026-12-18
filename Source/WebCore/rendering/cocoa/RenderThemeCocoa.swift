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

internal import Darwin
internal import Foundation
internal import WebCore_Private.Core.AffineTransform
internal import WebCore_Private.Core.AttachmentLayout
internal import WebCore_Private.Core.Color
internal import WebCore_Private.Core.ColorBlending
internal import WebCore_Private.Core.CornerRadii
internal import WebCore_Private.Core.Document
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.FloatPoint
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatRoundedRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.GraphicsContext
internal import WebCore_Private.Core.GraphicsContextSwiftBridge
internal import WebCore_Private.Core.HTMLButtonElement
internal import WebCore_Private.Core.HTMLInputElement
internal import WebCore_Private.Core.HTMLMediaElement
internal import WebCore_Private.Core.HTMLMeterElement
internal import WebCore_Private.Core.LayoutRect
internal import WebCore_Private.Core.Node
internal import WebCore_Private.Core.Page
internal import WebCore_Private.Core.PaintInfo
internal import WebCore_Private.Core.Path
internal import WebCore_Private.Core.RenderAttachment
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderElement
internal import WebCore_Private.Core.RenderLayerModelObject
internal import WebCore_Private.Core.RenderMeter
internal import WebCore_Private.Core.RenderProgress
internal import WebCore_Private.Core.RenderText
internal import WebCore_Private.Core.RenderTheme
internal import WebCore_Private.Core.RenderThemeCocoa
internal import WebCore_Private.Core.Settings
internal import WebCore_Private.Core.SharedBuffer
internal import WebCore_Private.Core.StyleColorOptions
#if WTF_PLATFORM_IOS_FAMILY
internal import pal.Core.system.ios.UserInterfaceIdiom
#endif

// MARK: - Colors and tint

extension WebCore.RenderThemeCocoa {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func pictureFrameColor(_ buttonRenderer: borrowing WebCore.RenderElement) -> WebCore.Color {
        self.systemColor(
            WebCore.CSSValueID.AppleSystemControlBackground,
            buttonRenderer.styleColorOptions(.Rendering)
        )
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformSpellingMarkerColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        let useDarkMode = options.contains(.UseDarkAppearance)
        return useDarkMode
            ? WebCore.Color.srgba(255, 140, 140, 217)
            : WebCore.Color.srgba(255, 59, 48, 191)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformDictationAlternativesMarkerColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        let useDarkMode = options.contains(.UseDarkAppearance)
        return useDarkMode
            ? WebCore.Color.srgba(40, 145, 255, 217)
            : WebCore.Color.srgba(0, 122, 255, 191)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func buttonTextColor(_ options: FormControlsStyleColorOptionSet, _ enabled: Bool) -> WebCore.Color {
        let cssValue = enabled ? WebCore.CSSValueID.AppleSystemLabel : WebCore.CSSValueID.AppleSystemTertiaryLabel
        return self.systemColor(cssValue, options)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isSubmitStyleButton(_ node: WebCore.Node?) -> Bool {
        if let input = WebCore.dynamicDowncastHTMLInputElement(node) {
            return input.isSubmitButton()
        }
        if let button = WebCore.dynamicDowncastHTMLButtonElement(node) {
            return button.isExplicitlySetSubmitButton()
        }
        return false
    }

    #if ENABLE_FORM_CONTROL_REFRESH
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func controlSupportsTints(_ box: borrowing WebCore.RenderElement) -> Bool {
        cocoaControlSupportsTints(box)
    }

    func cocoaControlSupportsTints(_ box: borrowing WebCore.RenderElement) -> Bool {
        #if WTF_PLATFORM_MAC
        let box = copy box
        switch box[.Style].usedAppearance() {
        case .Button:
            return isSubmitStyleButton(box.element())
        case .Checkbox, .Radio:
            return isChecked(box) || isIndeterminate(box)
        case .InnerSpinButton, .ListButton, .ProgressBar, .SliderHorizontal, .SliderVertical:
            return true
        case .Switch:
            return isChecked(box)
        default:
            break
        }
        #endif
        return false
    }
    #endif
}

// MARK: - Bleed avoidance and control colors

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeCocoaMayNeedBleedAvoidance(
    _ self: borrowing WebCore.RenderThemeCocoa,
    _ style: WebCore.LentConstComputedStyle
) -> Bool {
    if style.nativeAppearanceDisabled() {
        return true
    }

    switch style.pointee.usedAppearance() {
    case .BorderlessAttachment, .Button, .Checkbox:
        return false
    #if WTF_PLATFORM_MAC
    case .ColorWell, .ColorWellSwatch:
        return false
    #endif
    case .DefaultButton, .InnerSpinButton, .ListButton:
        return false
    #if WTF_PLATFORM_MAC
    case .Menulist:
        return false
    #else
    case .MenulistButton:
        return false
    #endif
    case .Meter, .ProgressBar, .PushButton, .Radio, .SearchField:
        return false
    #if WTF_PLATFORM_MAC
    case .SearchFieldCancelButton:
        return false
    #endif
    case .SearchFieldDecoration, .SearchFieldResultsButton, .SearchFieldResultsDecoration, .SquareButton, .Switch:
        return false
    case .SliderHorizontal, .SliderThumbHorizontal, .SliderThumbVertical, .SliderVertical, .TextArea, .TextField:
        return false
    default:
        return true
    }
}

private func foregroundColorForBackgroundColor(_ backgroundColor: WebCore.Color) -> WebCore.Color {
    backgroundColor.luminance() <= Double(WebCore.controlTintLuminanceThreshold)
        ? .white : .black
}

extension WebCore.RenderThemeCocoa {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func submitButtonTextColor(_ textRenderer: borrowing WebCore.RenderText) -> WebCore.Color {
        let textRenderer = copy textRenderer
        let isEnabled =
            if let controlRenderer = parentRendererOfRenderObject(textRenderer),
                let controlRenderer = parentRendererOfRenderObject(controlRenderer)
            {
                self.extractControlStyleStatesForRenderer(controlRenderer).contains(.Enabled)
            } else {
                true
            }

        let tintColor = self.controlTintColorWithContrast(textRenderer[.Style], textRenderer.styleColorOptions(.Rendering))
        let textColor = foregroundColorForBackgroundColor(tintColor)
        if isEnabled {
            return textColor
        }
        return textColor.colorWithAlphaMultipliedBy(textColor == .white ? 0.6 : 0.3)
    }
}

// MARK: - Repaint, paint and baseline geometry

#if ENABLE_FORM_CONTROL_REFRESH
private let sliderThumbShadowRadius: Float = 2
#endif

extension WebCore.RenderThemeCocoa {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func adjustedPaintRect(_ box: borrowing WebCore.RenderBox, _ paintRect: WebCore.LayoutRect) -> WebCore.LayoutRect {
        let box = copy box
        #if WTF_PLATFORM_IOS_FAMILY || (WTF_PLATFORM_MAC && ENABLE_FORM_CONTROL_REFRESH)
        // Workaround for <rdar://problem/6209763>. Force the painting bounds of checkboxes and radio controls to be square.
        switch box[.Style].usedAppearance() {
        case .Checkbox, .Radio:
            let side = min(paintRect.width().toFloat(), paintRect.height().toFloat())
            let y = paintRect.y().toFloat() + (box.borderBoxHeight().toFloat() - side) / 2 // Vertically center the checkbox.
            return WebCore.enclosingLayoutRect(WebCore.FloatRect(paintRect.x().toFloat(), y, side, side))
        default:
            break
        }
        #endif
        return paintRect
    }

    #if ENABLE_FORM_CONTROL_REFRESH
    func inflateRectForControlRendererForVectorBasedControls(
        _ renderer: borrowing WebCore.RenderElement,
        _ rect: WebCore.FloatRect
    ) -> WebCore.FloatRect? {
        let renderer = copy renderer
        guard renderer.settings().formControlRefreshEnabled() else {
            return nil
        }
        var inflated = rect
        switch renderer[.Style].usedAppearance() {
        case .SliderThumbHorizontal, .SliderThumbVertical:
            inflated.inflate(sliderThumbShadowRadius * renderer[.Style].usedZoom())
        default:
            break
        }
        return inflated
    }
    #endif

    #if ENABLE_ATTACHMENT_ELEMENT
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func attachmentBaseline(_ attachment: borrowing WebCore.RenderAttachment) -> CInt {
        WebCore.AttachmentLayout(attachment, .NonSelected).baseline
    }
    #endif
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeCocoaAdjustRepaintRect(
    _ self: borrowing WebCore.RenderThemeCocoa,
    _ renderer: borrowing WebCore.RenderBox,
    _ rect: WebCore.FloatRect
) -> WebCore.FloatRect {
    var repaintRect = rect
    self.inflateRectForControlRenderer(renderer, &repaintRect)
    renderer.physicalToBlockStartRelative(&repaintRect)
    return repaintRect
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeCocoaInflateRectForControlRenderer(
    _ self: borrowing WebCore.RenderThemeCocoa,
    _ renderer: borrowing WebCore.RenderElement,
    _ rect: WebCore.FloatRect
) -> WebCore.FloatRect {
    #if ENABLE_FORM_CONTROL_REFRESH
    if let inflated = self.inflateRectForControlRendererForVectorBasedControls(renderer, rect) {
        return inflated
    }
    #endif
    return rect
}

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func shouldHaveCapsLockIndicator(_ element: borrowing WebCore.HTMLInputElement) -> Bool {
        Self.canShowCapsLockIndicatorForSwift() && element.isPasswordField()
    }
}

// MARK: - Glyph paths

extension WebCore.Path {
    fileprivate mutating func move(_ x: Float, _ y: Float) {
        moveTo(WebCore.FloatPoint(x, y))
    }

    fileprivate mutating func line(_ x: Float, _ y: Float) {
        addLineTo(WebCore.FloatPoint(x, y))
    }

    fileprivate mutating func curve(_ x1: Float, _ y1: Float, _ x2: Float, _ y2: Float, _ x3: Float, _ y3: Float) {
        addBezierCurveTo(WebCore.FloatPoint(x1, y1), WebCore.FloatPoint(x2, y2), WebCore.FloatPoint(x3, y3))
    }
}

#if WTF_PLATFORM_MAC

private func chevronDownPath() -> WebCore.PathWithSize {
    var path = WebCore.Path()
    path.move(35.48, 38.029)
    path.curve(36.904, 38.029, 38.125, 37.5, 39.223, 36.361)
    path.line(63.352, 11.987)
    path.curve(64.206, 11.092, 64.695, 9.993, 64.695, 8.691)
    path.curve(64.695, 6.046, 62.579, 3.971, 59.975, 3.971)
    path.curve(58.714, 3.971, 57.493, 4.5, 56.557, 5.436)
    path.line(35.52, 26.839)
    path.line(14.443, 5.436)
    path.curve(13.507, 4.5, 12.327, 3.971, 10.984, 3.971)
    path.curve(8.38, 3.971, 6.305, 6.046, 6.305, 8.691)
    path.curve(6.305, 9.993, 6.753, 11.092, 7.648, 11.987)
    path.line(31.777, 36.36)
    path.curve(32.916, 37.499, 34.096, 38.028, 35.48, 38.028)
    return WebCore.PathWithSize(path: path, originalSize: WebCore.FloatSize(71.0, 42.0))
}

#endif

// AffineTransform().translate(tx, ty).scale(scale), entry by entry: the identity's translation is 0 plus the offset.
private func translatedThenScaledFromIdentity(_ tx: Double, _ ty: Double, _ scale: Double) -> WebCore.AffineTransform {
    WebCore.AffineTransform(1 * scale, 0 * scale, 0 * scale, 1 * scale, 0 + tx, 0 + ty)
}

#if ENABLE_FORM_CONTROL_REFRESH

private func checkboxGlyphPath(_ paintRect: WebCore.FloatRect, _ indeterminate: Bool) -> WebCore.Path {
    var glyphPath = WebCore.Path()

    if indeterminate {
        let indeterminateBarSize = WebCore.FloatSize(0.40625 * paintRect.width(), 0.15625 * paintRect.height())
        let indeterminateBarRoundingRadius = indeterminateBarSize.height() / 2
        let center = paintRect.center()
        let indeterminateBarLocation = WebCore.FloatPoint(
            center.x() - indeterminateBarSize.width() / 2,
            center.y() - indeterminateBarSize.height() / 2
        )

        let indeterminateBarRect = WebCore.FloatRect(indeterminateBarLocation, indeterminateBarSize)
        glyphPath.addRoundedRect(
            indeterminateBarRect,
            WebCore.FloatSize(indeterminateBarRoundingRadius, indeterminateBarRoundingRadius)
        )
        return glyphPath
    }

    glyphPath.move(28.174, 68.652)
    glyphPath.curve(31.006, 68.652, 33.154, 67.578, 34.668, 65.332)
    glyphPath.line(70.02, 11.28)
    glyphPath.curve(71.094, 9.62, 71.582, 8.107, 71.582, 6.642)
    glyphPath.curve(71.582, 2.784, 68.652, 0.001, 64.697, 0.001)
    glyphPath.curve(62.012, 0.001, 60.352, 0.978, 58.691, 3.565)
    glyphPath.line(28.027, 52.1)
    glyphPath.line(12.354, 32.52)
    glyphPath.curve(10.84, 30.664, 9.18, 29.834, 6.884, 29.834)
    glyphPath.curve(2.882, 29.834, 0.0, 32.666, 0.0, 36.572)
    glyphPath.curve(0.0, 38.282, 0.537, 39.795, 2.002, 41.504)
    glyphPath.line(21.826, 65.625)
    glyphPath.curve(23.536, 67.675, 25.536, 68.652, 28.174, 68.652)

    let checkmarkWidth: Float = 71.582
    let checkmarkToRectWidthRatio: Float = 0.581875
    let topPaddingToHeightRatio: Float = 0.24375
    let scale = (checkmarkToRectWidthRatio * paintRect.width()) / checkmarkWidth

    let dx = paintRect.center().x() - (checkmarkWidth * scale * 0.5)
    let dy = paintRect.y() + (paintRect.height() * topPaddingToHeightRatio)

    glyphPath.transform(translatedThenScaledFromIdentity(Double(dx), Double(dy), Double(scale)))
    return glyphPath
}

#endif

// MARK: - Shared painting helpers

#if ENABLE_FORM_CONTROL_REFRESH

private func formControlRefreshEnabled(_ renderer: borrowing WebCore.RenderElement) -> Bool {
    renderer.settings().formControlRefreshEnabled()
}

private func formControlRefreshEnabled(_ element: WebCore.Element?) -> Bool {
    element?.document().settings().formControlRefreshEnabled() ?? false
}

private func colorCompositedOverCanvasColor(
    _ color: WebCore.Color,
    _ styleColorOptions: FormControlsStyleColorOptionSet
) -> WebCore.Color {
    let backingColor = WebCore.RenderTheme.singleton().systemColor(.Canvas, styleColorOptions)
    return WebCore.blendSourceOver(backingColor, color)
}

private func colorCompositedOverCanvasColor(
    _ cssValue: WebCore.CSSValueID,
    _ styleColorOptions: FormControlsStyleColorOptionSet
) -> WebCore.Color {
    let backingColor = WebCore.RenderTheme.singleton().systemColor(.Canvas, styleColorOptions)
    let foregroundColor = WebCore.RenderTheme.singleton().systemColor(cssValue, styleColorOptions)
    return WebCore.blendSourceOver(backingColor, foregroundColor)
}

private func drawFocusRingForPathForVectorBasedControls(
    _ box: borrowing WebCore.RenderElement,
    _ paintInfo: WebCore.PaintInfoView,
    _ rect: WebCore.FloatRect,
    _ path: WebCore.Path
) {
    WebCore.RenderThemeCocoa.drawFocusRingForPathForVectorBasedControlsForSwift(copy box, paintInfo, rect, path)
}

#if WTF_PLATFORM_MAC

private func highContrastOutlineColor(_ styleColorOptions: FormControlsStyleColorOptionSet) -> WebCore.Color {
    let labelColor = WebCore.RenderTheme.singleton().systemColor(.AppleSystemLabel, styleColorOptions)
    return labelColor.colorWithAlphaMultipliedBy(0.65)
}

private func drawHighContrastOutline(
    _ context: WebCore.LentGraphicsContext,
    _ path: WebCore.Path,
    _ styleColorOptions: FormControlsStyleColorOptionSet
) {
    let highContrastOutlineThickness: Float = 1

    context.save()
    defer { context.restore() }

    let outlineColor = highContrastOutlineColor(styleColorOptions)

    context.clipPath(path)
    context.setStrokeThickness(highContrastOutlineThickness * 2)
    context.setStrokeColor(outlineColor)
    context.strokePath(path)
}

#endif

private func controlIsFocusedWithOutlineStyleAutoForVectorBasedControls(_ renderer: borrowing WebCore.RenderElement) -> Bool {
    let renderer = copy renderer
    if !WebCore.RenderTheme.singleton().isFocused(renderer) {
        return false
    }
    return WebCore.formControlsOutlineStyleIsAuto(renderer[.Style])
}

private let checkboxRadioBorderDisabledOpacityForVectorBasedControls: Float = 0.5

private func checkboxRadioIndicatorColorForVectorBasedControls(
    _ tintColor: WebCore.Color,
    _ states: FormControlsControlStyleStateSet,
    _ styleColorOptions: FormControlsStyleColorOptionSet
) -> WebCore.Color {
    var indicatorColor = foregroundColorForBackgroundColor(tintColor)
    #if WTF_PLATFORM_MAC
    let isWindowActive = states.contains(.WindowActive)
    indicatorColor =
        isWindowActive
        ? indicatorColor : WebCore.RenderTheme.singleton().systemColor(.AppleSystemLabel, styleColorOptions)
    #endif
    let isEnabled = states.contains(.Enabled)

    if !isEnabled {
        indicatorColor = indicatorColor.colorWithAlphaMultipliedBy(checkboxRadioBorderDisabledOpacityForVectorBasedControls)
    }

    return indicatorColor
}

private func checkboxRadioBorderColorForVectorBasedControls(
    _ states: FormControlsControlStyleStateSet,
    _ styleColorOptions: FormControlsStyleColorOptionSet
) -> WebCore.Color {
    let defaultBorderColor = WebCore.RenderTheme.singleton().systemColor(.AppleSystemSecondaryLabel, styleColorOptions)

    if !states.contains(.Enabled) {
        return defaultBorderColor.colorWithAlphaMultipliedBy(checkboxRadioBorderDisabledOpacityForVectorBasedControls)
    }

    if states.contains(.Pressed) {
        return WebCore.RenderThemeCocoa.platformAdjustedColorForPressedStateForSwift(defaultBorderColor, styleColorOptions)
    }

    return defaultBorderColor
}

private func adjustCheckboxRadioBackgroundColorDisabledState(
    _ backgroundColor: WebCore.Color,
    _ states: FormControlsControlStyleStateSet,
    _ styleColorOptions: FormControlsStyleColorOptionSet
) -> WebCore.Color {
    #if WTF_PLATFORM_IOS_FAMILY
    let isEmpty = !(states.contains(.Checked) || states.contains(.Indeterminate))
    if PAL.currentUserInterfaceIdiomIsVision() {
        let disabledBackgroundColor = WebCore.RenderTheme.singleton()
            .systemColor(
                isEmpty ? .WebkitControlBackground : .AppleSystemOpaqueTertiaryFill,
                styleColorOptions
            )
        return colorCompositedOverCanvasColor(disabledBackgroundColor, styleColorOptions)
    }
    #endif
    let disabledBackgroundColor = backgroundColor.colorWithAlphaMultipliedBy(checkboxRadioBorderDisabledOpacityForVectorBasedControls)
    return colorCompositedOverCanvasColor(disabledBackgroundColor, styleColorOptions)
}

// MARK: - Shapes

private struct ControlShape {
    var path: WebCore.Path?
    var boundingRect: WebCore.FloatRect
    var cornerRadius: Float

    init(_ shape: WebCore.RoundedShape) {
        path = shape.path.value
        boundingRect = shape.boundingRect
        cornerRadius = shape.cornerRadius
    }
}

private func shapeForCheckbox(_ rect: WebCore.FloatRect) -> ControlShape {
    ControlShape(WebCore.RenderThemeCocoa.shapeForCheckboxForSwift(rect))
}

private func shapeForRadioButton(_ rect: WebCore.FloatRect) -> ControlShape {
    ControlShape(WebCore.RenderThemeCocoa.shapeForRadioButtonForSwift(rect))
}

private func shapeForSearchField(_ box: borrowing WebCore.RenderElement, _ rect: WebCore.FloatRect) -> ControlShape {
    ControlShape(WebCore.RenderThemeCocoa.shapeForSearchFieldForSwift(copy box, rect))
}

private func shapeForSliderThumb(_ box: borrowing WebCore.RenderElement, _ rect: WebCore.FloatRect) -> ControlShape {
    ControlShape(WebCore.RenderThemeCocoa.shapeForSliderThumbForSwift(copy box, rect))
}

// MARK: - Checkbox, radio and button

private func drawShapeWithBorder(
    _ context: WebCore.LentGraphicsContext,
    _ deviceScaleFactor: Float,
    _ path: WebCore.Path,
    _ boundingRect: WebCore.FloatRect,
    _ backgroundColor: WebCore.Color,
    _ borderThickness: Float,
    _ borderColor: WebCore.Color
) {
    context.save()
    defer { context.restore() }

    // Despite the border and background being painted with the same clip, the background
    // may bleed past the border unless we scale it down slightly.

    let shrunkRect = context.shrinkRectByOneDevicePixel(boundingRect, deviceScaleFactor)
    let backgroundScale = WebCore.FloatSize(shrunkRect.width() / boundingRect.width(), shrunkRect.height() / boundingRect.height())

    context.clipPath(path, .EvenOdd)

    context.save()
    let center = boundingRect.center()
    context.translate(center.x(), center.y())
    context.scale(backgroundScale)
    context.translate(-center.x(), -center.y())
    context.setFillColor(backgroundColor)
    context.fillPath(path)
    context.restore()

    context.setStrokeColor(borderColor)
    context.setStrokeThickness(borderThickness * 2)
    context.strokePath(path)
}

private func checkboxRadioBackgroundGradientStopsForVectorBasedControls(
    _ states: FormControlsControlStyleStateSet
) -> WebCore.GradientColorStops? {
    // FIXME: This is just a copy of RenderThemeIOS::checkboxRadioBackgroundGradient(...). Refactor to remove this duplicate code.
    let isPressed = states.contains(.Pressed)
    if isPressed {
        return nil
    }

    let isEmpty = !(states.contains(.Checked) || states.contains(.Indeterminate))
    var stops = WebCore.GradientColorStops()
    stops.addColorStop(
        WebCore.GradientColorStop(offset: 0, color: WebCore.GraphicsContextSwiftBridge.displayP3Color(0, 0, 0, isEmpty ? 0.05 : 0.125))
    )
    stops.addColorStop(WebCore.GradientColorStop(offset: 1, color: WebCore.GraphicsContextSwiftBridge.displayP3Color(0, 0, 0, 0)))
    return stops
}

private func paintCheckboxRadioInnerShadow(
    _ context: WebCore.LentGraphicsContext,
    _ shape: ControlShape,
    _ states: FormControlsControlStyleStateSet,
    _ isCheckbox: Bool
) {
    context.save()
    defer { context.restore() }

    let paintRect = shape.boundingRect
    let cornerRadius = shape.cornerRadius

    if let stops = checkboxRadioBackgroundGradientStopsForVectorBasedControls(states) {
        context.setFillLinearGradient(paintRect.minXMinYCorner(), paintRect.maxXMaxYCorner(), stops)
        context.fillPath(shape.path ?? WebCore.Path())
    }

    let innerShadowOffset = WebCore.FloatSize(2, 2)
    let innerShadowBlur: Float = 3

    let isEmpty = !(states.contains(.Checked) || states.contains(.Indeterminate))
    let firstShadowColor = WebCore.GraphicsContextSwiftBridge.displayP3Color(0, 0, 0, isEmpty ? 0.05 : 0.1)
    context.setDropShadow(innerShadowOffset, innerShadowBlur, firstShadowColor)
    context.setFillColor(.black)

    var innerShadowPath = WebCore.Path()
    var innerShadowRect = paintRect
    innerShadowRect.inflate(max(innerShadowOffset.width(), innerShadowOffset.height()) + innerShadowBlur)
    innerShadowPath.addRect(innerShadowRect)

    var innerShadowHoleRect = paintRect
    // FIXME: This is not from the spec; but without it we get antialiasing fringe from the fill; we need a better solution.
    innerShadowHoleRect.inflate(0.5)

    if isCheckbox {
        innerShadowPath.addContinuousRoundedRect(innerShadowHoleRect, cornerRadius, cornerRadius)
    } else {
        innerShadowPath.addEllipseInRect(innerShadowHoleRect)
    }

    context.setFillRule(.EvenOdd)
    context.fillPath(innerShadowPath)

    let secondShadowColor = WebCore.GraphicsContextSwiftBridge.displayP3Color(1, 1, 1, 0.5)
    context.setDropShadow(WebCore.FloatSize(0, 0), 1, secondShadowColor)

    context.fillPath(innerShadowPath)
}

extension WebCore.RenderThemeCocoa {
    func checkboxRadioBackgroundColorForVectorBasedControls(
        _ style: borrowing WebCore.Style.ComputedStyle,
        _ states: FormControlsControlStyleStateSet,
        _ styleColorOptions: FormControlsStyleColorOptionSet
    ) -> WebCore.Color {
        let isEmpty = !(states.contains(.Checked) || states.contains(.Indeterminate))

        let tintColor = self.controlTintColorWithContrast(style, styleColorOptions)

        #if WTF_PLATFORM_IOS_FAMILY
        if PAL.currentUserInterfaceIdiomIsVision() {
            let backgroundColor = isEmpty ? WebCore.GraphicsContextSwiftBridge.displayP3Color(0.835, 0.835, 0.835, 1) : tintColor
            return colorCompositedOverCanvasColor(backgroundColor, styleColorOptions)
        }

        let backgroundColor = isEmpty ? self.systemColor(.WebkitControlBackground, styleColorOptions) : tintColor
        #else
        let isWindowActive = states.contains(.WindowActive)

        let backgroundColor =
            if isEmpty {
                self.systemColor(.WebkitControlBackground, styleColorOptions)
            } else if !isWindowActive {
                self.systemColor(.AppleSystemTertiaryFill, styleColorOptions)
            } else {
                tintColor
            }
        #endif

        return colorCompositedOverCanvasColor(backgroundColor, styleColorOptions)
    }
}

private func shapeForButton(_ box: borrowing WebCore.RenderElement, _ rect: WebCore.FloatRect) -> ControlShape {
    ControlShape(WebCore.RenderThemeCocoa.shapeForButtonForSwift(copy box, rect))
}

private let checkboxRadioBorderWidthForVectorBasedControls: Float = 1.5

extension WebCore.RenderThemeCocoa {
    func paintCheckboxForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        // FIXME: A pre-existing flicker issue caused by a delay between the pressed state ending
        // and the new checked state updating is now more apparent due to color changes in the
        // pressed state.

        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        let checkboxShape = shapeForCheckbox(rect)
        guard let path = checkboxShape.path else {
            return false
        }

        let paintRect = checkboxShape.boundingRect

        #if WTF_PLATFORM_IOS_FAMILY
        let isVision = PAL.currentUserInterfaceIdiomIsVision()
        #else
        let isVision = false
        #endif

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let controlStates = self.extractControlStyleStatesForRenderer(box)
        let deviceScaleFactor = box.document().deviceScaleFactor()
        let styleColorOptions = box.styleColorOptions(.Rendering)
        let usedZoom = box[.Style].usedZoom()

        let isEnabled = controlStates.contains(.Enabled)
        let isPressed = controlStates.contains(.Pressed)

        var backgroundColor = self.checkboxRadioBackgroundColorForVectorBasedControls(box[.Style], controlStates, styleColorOptions)
        let indicatorColor = checkboxRadioIndicatorColorForVectorBasedControls(backgroundColor, controlStates, styleColorOptions)

        if !isEnabled {
            backgroundColor = adjustCheckboxRadioBackgroundColorDisabledState(backgroundColor, controlStates, styleColorOptions)
        } else if isPressed {
            backgroundColor = WebCore.RenderThemeCocoa.platformAdjustedColorForPressedStateForSwift(backgroundColor, styleColorOptions)
        }

        let checked = controlStates.contains(.Checked)
        let indeterminate = controlStates.contains(.Indeterminate)
        let empty = !checked && !indeterminate

        if controlIsFocusedWithOutlineStyleAutoForVectorBasedControls(box) {
            drawFocusRingForPathForVectorBasedControls(box, paintInfo, paintRect, path)
        }

        context.clipPath(path, .EvenOdd)

        if empty {
            #if WTF_PLATFORM_IOS_FAMILY
            if isVision {
                context.setFillColor(backgroundColor)
                context.fillPath(path)

                paintCheckboxRadioInnerShadow(context, checkboxShape, controlStates, true)
            } else {
                let borderColor = checkboxRadioBorderColorForVectorBasedControls(controlStates, styleColorOptions)
                let borderThickness = checkboxRadioBorderWidthForVectorBasedControls * usedZoom
                context.setStrokeStyle(.SolidStroke)

                drawShapeWithBorder(context, deviceScaleFactor, path, paintRect, backgroundColor, borderThickness, borderColor)
            }
            #else
            let borderColor = checkboxRadioBorderColorForVectorBasedControls(controlStates, styleColorOptions)
            let borderThickness = checkboxRadioBorderWidthForVectorBasedControls * usedZoom
            context.setStrokeStyle(.SolidStroke)

            drawShapeWithBorder(context, deviceScaleFactor, path, paintRect, backgroundColor, borderThickness, borderColor)
            #endif

            return true
        }

        context.setFillColor(backgroundColor)
        context.fillPath(path)

        #if WTF_PLATFORM_IOS_FAMILY
        if isVision {
            paintCheckboxRadioInnerShadow(context, checkboxShape, controlStates, true)
        }
        #endif

        context.setFillColor(indicatorColor)
        context.fillPath(checkboxGlyphPath(paintRect, indeterminate))

        #if WTF_PLATFORM_MAC
        if themeMacUserPreferredContrast() == .MoreContrast {
            drawHighContrastOutline(context, path, box.styleColorOptions(.Rendering))
        }
        #endif

        return true
    }

    func paintRadioForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        #if WTF_PLATFORM_IOS_FAMILY
        let isVision = PAL.currentUserInterfaceIdiomIsVision()
        #else
        let isVision = false
        #endif

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let radioShape = shapeForRadioButton(rect)
        guard let boundingPath = radioShape.path else {
            return false
        }

        let paintRect = radioShape.boundingRect

        let controlStates = self.extractControlStyleStatesForRenderer(box)
        let deviceScaleFactor = box.document().deviceScaleFactor()
        let styleColorOptions = box.styleColorOptions(.Rendering)
        let usedZoom = box[.Style].usedZoom()

        let isEnabled = controlStates.contains(.Enabled)
        let isPressed = controlStates.contains(.Pressed)

        var backgroundColor = self.checkboxRadioBackgroundColorForVectorBasedControls(box[.Style], controlStates, styleColorOptions)
        let indicatorColor = checkboxRadioIndicatorColorForVectorBasedControls(backgroundColor, controlStates, styleColorOptions)

        if !isEnabled {
            backgroundColor = adjustCheckboxRadioBackgroundColorDisabledState(backgroundColor, controlStates, styleColorOptions)
        } else if isPressed {
            backgroundColor = WebCore.RenderThemeCocoa.platformAdjustedColorForPressedStateForSwift(backgroundColor, styleColorOptions)
        }

        #if WTF_PLATFORM_IOS_FAMILY
        if isVision {
            context.save()
            context.clipPath(boundingPath, .EvenOdd)
            context.setFillColor(backgroundColor)
            context.fillPath(boundingPath)
            paintCheckboxRadioInnerShadow(context, radioShape, controlStates, false)
            context.restore()
        }
        #endif

        if controlStates.contains(.Checked) {
            if !isVision {
                context.setFillColor(backgroundColor)
                context.fillPath(boundingPath)
            }

            let innerInverseRatio: Float = 7 / 20.0

            var innerCircleRect = paintRect
            innerCircleRect.inflateX(-innerCircleRect.width() * innerInverseRatio)
            innerCircleRect.inflateY(-innerCircleRect.height() * innerInverseRatio)

            context.setFillColor(indicatorColor)
            context.fillEllipse(innerCircleRect)

            #if WTF_PLATFORM_MAC
            if themeMacUserPreferredContrast() == .MoreContrast {
                drawHighContrastOutline(context, boundingPath, box.styleColorOptions(.Rendering))
            }
            #endif
        } else if !isVision {
            let borderColor = checkboxRadioBorderColorForVectorBasedControls(controlStates, styleColorOptions)
            let borderThickness = checkboxRadioBorderWidthForVectorBasedControls * usedZoom

            drawShapeWithBorder(context, deviceScaleFactor, boundingPath, paintRect, backgroundColor, borderThickness, borderColor)
        }

        if controlIsFocusedWithOutlineStyleAutoForVectorBasedControls(box) {
            drawFocusRingForPathForVectorBasedControls(box, paintInfo, paintRect, boundingPath)
        }

        return true
    }

    func paintButtonForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        let deviceScaleFactor = box.document().deviceScaleFactor()
        let styleColorOptions = box.styleColorOptions(.Rendering)

        let zoomScale = box[.Style].usedZoom()
        let borderWidth = zoomScale

        let states = self.extractControlStyleStatesForRenderer(box)
        let isEnabled = states.contains(.Enabled)

        #if WTF_PLATFORM_MAC
        let isWindowActive = states.contains(.WindowActive)
        #else
        let isWindowActive = true
        #endif

        var backgroundColor =
            if WebCore.RenderTheme.singleton().isDefault(box)
                || (isSubmitStyleButton(box.element()) && isWindowActive)
            {
                self.controlTintColorWithContrast(box[.Style], styleColorOptions)
            } else {
                colorCompositedOverCanvasColor(.AppleSystemOpaqueSecondaryFill, styleColorOptions)
            }

        if !isEnabled {
            backgroundColor = backgroundColor.colorWithAlphaMultipliedBy(Float(WebCore.kDisabledControlAlpha))
        } else if states.contains(.Pressed) {
            backgroundColor = WebCore.RenderThemeCocoa.platformAdjustedColorForPressedStateForSwift(backgroundColor, styleColorOptions)
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let buttonShape = shapeForButton(box, rect)
        guard let path = buttonShape.path else {
            return false
        }

        let boundingRect = buttonShape.boundingRect

        #if WTF_PLATFORM_MAC
        let userPrefersContrast = themeMacUserPreferredContrast() == .MoreContrast
        let borderColor =
            userPrefersContrast
            ? highContrastOutlineColor(styleColorOptions) : self.systemColor(.WebkitControlBackground, styleColorOptions)
        #else
        let borderColor = self.systemColor(.WebkitControlBackground, styleColorOptions)
        #endif

        drawShapeWithBorder(context, deviceScaleFactor, path, boundingRect, backgroundColor, borderWidth, borderColor)

        if controlIsFocusedWithOutlineStyleAutoForVectorBasedControls(box) {
            drawFocusRingForPathForVectorBasedControls(box, paintInfo, boundingRect, path)
        }

        return true
    }
}

#endif // ENABLE_FORM_CONTROL_REFRESH

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintCheckbox(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintCheckboxForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:4837, RenderTheme::paintCheckbox(box, paintInfo, rect)
        return super.paintCheckbox(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintRadio(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintRadioForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:4857, RenderTheme::paintRadio(box, paintInfo, rect)
        return super.paintRadio(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintButton(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintButtonForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:4877, RenderTheme::paintButton(box, paintInfo, rect)
        return super.paintButton(box, paintInfo, rect)
    }
}

// MARK: - Control parts

#if ENABLE_FORM_CONTROL_REFRESH
extension WebCore.RenderThemeCocoa {
    func canCreateControlPartForRendererForVectorBasedControls(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        let renderer = copy renderer
        switch renderer[.Style].usedAppearance() {
        case .SliderThumbHorizontal, .SliderThumbVertical, .SliderHorizontal, .SliderVertical, .Meter, .Checkbox, .Radio,
            .ProgressBar, .Switch, .SearchFieldCancelButton, .SearchFieldResultsButton, .SearchFieldResultsDecoration,
            .SearchField, .Button, .DefaultButton, .PushButton, .SquareButton, .InnerSpinButton, .ColorWell, .ColorWellSwatch,
            .ColorWellSwatchOverlay, .ColorWellSwatchWrapper, .TextArea, .TextField, .ListButton:
            return !renderer.settings().formControlRefreshEnabled()
        #if ENABLE_APPLE_PAY
        case .ApplePayButton:
            return true
        #endif
        #if ENABLE_SERVICE_CONTROLS
        case .ImageControlsButton:
            return true
        #endif
        default:
            return false
        }
    }

    func canCreateControlPartForBorderOnlyForVectorBasedControls(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        let renderer = copy renderer
        switch renderer[.Style].usedAppearance() {
        case .TextArea, .TextField:
            return !renderer.settings().formControlRefreshEnabled()
        case .Listbox:
            return true
        default:
            return false
        }
    }

    func canCreateControlPartForDecorationsForVectorBasedControls(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        let renderer = copy renderer
        return renderer[.Style].usedAppearance() == .MenulistButton
    }
}
#endif

// MARK: - Text field and text area

private let borderThicknessForTextBasedControl: Float = 0.5

private func listButtonControlSizeForBlockSize(_ size: Float) -> WebCore.ControlSize {
    if size < 9 {
        return .Micro
    }
    if size < 13 {
        return .Mini
    }
    if size < 17 {
        return .Small
    }
    if size < 19 {
        return .Medium
    }
    if size < 25 {
        return .Large
    }

    return .ExtraLarge
}

#if WTF_PLATFORM_MAC
private func listButtonCornerRadius(_ controlSize: WebCore.ControlSize) -> Float {
    switch controlSize {
    case .Micro:
        return 0
    case .Mini:
        return 2.5
    case .Small:
        return 3.5
    case .Medium:
        return 4.5
    case .Large:
        return 5.5
    case .ExtraLarge:
        return 6.5
    @unknown default:
        fatalError("Unknown control size")
    }
}

private func cornerRadiusForConcentricTextBasedControl(
    _ box: borrowing WebCore.RenderElement,
    _ rect: WebCore.FloatRect
) -> Float {
    let box = copy box
    guard let renderBox = WebCore.dynamicDowncastRenderBox(box) else {
        return WebCore.defaultCornerRadiusForTextBasedControls
    }

    let usedZoom = box[.Style].usedZoom()

    // We don't have the paint rect for our inner button, so we cannot determine
    // concentricity by comparing paint rects. Instead, we'll compare the absolute
    // content box rect for the inner button with our own absolute padding box.
    //
    // The input's border widths will have no impact on whether the control can be
    // concentric or not because the UA style sets it to an equal width on all sides.
    // The UA border width is guaranteed at this point; if an author set a different
    // value, the control would have lost native appearance.

    guard let child = renderBox.lastChildBox(), let grandchild = child.lastChildBox() else {
        return WebCore.defaultCornerRadiusForTextBasedControls * usedZoom
    }

    let innerButtonAppearance = grandchild[.Style].usedAppearance()
    let hasSpinButton = innerButtonAppearance == .InnerSpinButton
    let hasListButton = innerButtonAppearance == .ListButton

    guard hasSpinButton || hasListButton else {
        return WebCore.defaultCornerRadiusForTextBasedControls * usedZoom
    }

    let contentBoxRect = grandchild.contentBoxRect()
    var innerButtonContentRect = WebCore.FloatRect(
        contentBoxRect.x().toFloat(),
        contentBoxRect.y().toFloat(),
        contentBoxRect.width().toFloat(),
        contentBoxRect.height().toFloat()
    )
    // During painting, list buttons use all of their content box, but spin buttons
    // maintain a specific aspect-ratio and thus may leave some of the box unused. If
    // the inner button is a spin button, find the rect for the painted spin button.
    if hasSpinButton {
        innerButtonContentRect = WebCore.RenderThemeCocoa.spinButtonRectForContentRectForSwift(box, innerButtonContentRect)
    }
    // Safety: wasFixed is null, so nothing is written through it.
    // C++: RenderThemeCocoa.mm:2950, grandchild->localToAbsolute()
    let innerButtonOrigin = unsafe grandchild.localToAbsolute(WebCore.FloatPoint(), .init(), nil)
    innerButtonContentRect.move(innerButtonOrigin.x(), innerButtonOrigin.y())

    let isInlineFlipped = renderBox.writingMode().isInlineFlipped()
    let isVertical = renderBox.writingMode().isVertical()

    let leftPadding = renderBox.paddingLeft().toFloat()
    let rightPadding = renderBox.paddingRight().toFloat()
    let topPadding = renderBox.paddingTop().toFloat()
    let bottomPadding = renderBox.paddingBottom().toFloat()

    var controlPaddingBox = renderBox.contentBoxRect()
    // Safety: wasFixed is null, so nothing is written through it.
    // C++: RenderThemeCocoa.mm:2966, renderBox->localToAbsolute()
    let absPos = unsafe renderBox.localToAbsolute(WebCore.FloatPoint(), .init(), nil)
    controlPaddingBox.move(absPos.x() - leftPadding, absPos.y() - topPadding)
    controlPaddingBox.setSize(
        WebCore.LayoutSize(
            WebCore.LayoutUnit(Double(controlPaddingBox.width().toFloat() + leftPadding + rightPadding)),
            WebCore.LayoutUnit(Double(controlPaddingBox.height().toFloat() + topPadding + bottomPadding))
        )
    )

    let topDistance = innerButtonContentRect.y() - controlPaddingBox.y().toFloat()
    let bottomDistance = controlPaddingBox.maxXMaxYCorner().y().toFloat() - innerButtonContentRect.maxXMaxYCorner().y()
    let leftDistance = innerButtonContentRect.x() - controlPaddingBox.x().toFloat()
    let rightDistance = controlPaddingBox.maxXMaxYCorner().x().toFloat() - innerButtonContentRect.maxXMaxYCorner().x()

    var inlineDistance: Float
    let canBeConcentric: Bool

    if isVertical {
        inlineDistance = isInlineFlipped ? topDistance : bottomDistance
        canBeConcentric =
            WTF.areEssentiallyEqual(inlineDistance, leftDistance, Float.ulpOfOne)
            && WTF.areEssentiallyEqual(inlineDistance, rightDistance, Float.ulpOfOne)
    } else {
        inlineDistance = isInlineFlipped ? leftDistance : rightDistance
        canBeConcentric =
            WTF.areEssentiallyEqual(inlineDistance, topDistance, Float.ulpOfOne)
            && WTF.areEssentiallyEqual(inlineDistance, bottomDistance, Float.ulpOfOne)
    }

    if canBeConcentric {
        // So far, we have the distance from the outer edge of the painted inner
        // button to the inner edge of the input's CSS border. Use this to determine
        // the distance between the button's outer edge to the inner edge of the
        // *painted* border.
        let cssBorderThickness = renderBox.borderTop().toFloat()
        inlineDistance += cssBorderThickness - borderThicknessForTextBasedControl * usedZoom

        let innerButtonCornerRadius: Float
        if hasListButton {
            let listButtonBlockLength = isVertical ? innerButtonContentRect.width() : innerButtonContentRect.height()

            let innerButtonControlSize = listButtonControlSizeForBlockSize(listButtonBlockLength / usedZoom)
            innerButtonCornerRadius = listButtonCornerRadius(innerButtonControlSize) * usedZoom
        } else {
            innerButtonCornerRadius = innerButtonContentRect.height() * 0.25
        }

        let minRectLength = min(rect.width(), rect.height())
        let candidateRadius = max(innerButtonCornerRadius + inlineDistance, 0)

        if candidateRadius <= 0.4 * minRectLength {
            return candidateRadius
        }

        // The calculated radius would result in a very round control. Allow the
        // radius only if it wouldn't cause the control shape to near a circle.
        let inlineLength = isVertical ? rect.height() : rect.width()
        if inlineLength >= candidateRadius * 3 {
            return min(candidateRadius, minRectLength * 0.5)
        }
    }

    return WebCore.defaultCornerRadiusForTextBasedControls * usedZoom
}
#endif

#if WTF_PLATFORM_VISION
private func paintTextAreaOrTextFieldInnerShadow(
    _ context: WebCore.LentGraphicsContext,
    _ rect: WebCore.FloatRect,
    _ cornerRadius: Float
) {
    context.save()
    defer { context.restore() }

    var path = WebCore.Path()
    path.addContinuousRoundedRect(rect, cornerRadius, cornerRadius)

    context.setFillColor(WebCore.Color.srgba(0, 0, 0, 10))
    context.drawPath(path)
    context.clipPath(path)

    let innerShadowOffsetHeight: Float = 5
    let innerShadowBlur: Float = 10
    let innerShadowColor = WebCore.GraphicsContextSwiftBridge.displayP3Color(0, 0, 0, 0.04)
    context.setDropShadow(WebCore.FloatSize(0, innerShadowOffsetHeight), innerShadowBlur, innerShadowColor)
    context.setFillColor(.black)

    var innerShadowPath = WebCore.Path()
    var innerShadowRect = rect
    innerShadowRect.inflate(innerShadowOffsetHeight + innerShadowBlur)
    innerShadowPath.addRect(innerShadowRect)

    var innerShadowHoleRect = rect
    // FIXME: This is not from the spec; but without it we get antialiasing fringe from the fill; we need a better solution.
    innerShadowHoleRect.inflate(0.5)
    innerShadowPath.addContinuousRoundedRect(innerShadowHoleRect, cornerRadius, cornerRadius)

    context.setFillRule(.EvenOdd)
    context.fillPath(innerShadowPath)
}
#endif

private func paintTextAreaOrTextField(
    _ box: borrowing WebCore.RenderElement,
    _ paintInfo: WebCore.PaintInfoView,
    _ rect: WebCore.FloatRect
) -> Bool {
    let box = copy box
    if !formControlRefreshEnabled(box) {
        return false
    }

    let context = paintInfo.lentContext()
    context.save()
    defer { context.restore() }

    let usedZoom = box[.Style].usedZoom()

    #if WTF_PLATFORM_MAC
    let cornerRadius =
        if let input = WebCore.dynamicDowncastHTMLInputElement(box.element()), input.hasDataList() || input.isNumberField() {
            cornerRadiusForConcentricTextBasedControl(box, rect)
        } else {
            WebCore.defaultCornerRadiusForTextBasedControls * usedZoom
        }
    #else
    let cornerRadius = WebCore.defaultCornerRadiusForTextBasedControls * usedZoom
    #endif

    #if WTF_PLATFORM_VISION
    if PAL.currentUserInterfaceIdiomIsVision() {
        paintTextAreaOrTextFieldInnerShadow(context, rect, cornerRadius)
        return true
    }
    #endif

    let styleColorOptions = box.styleColorOptions(.Rendering)
    var backgroundColor = box[.Style].visitedDependentUsedBackgroundColor(.init(), .Rendering)
    #if WTF_PLATFORM_MAC
    let prefersContrast = themeMacUserPreferredContrast() == .MoreContrast
    var borderColor =
        prefersContrast
        ? highContrastOutlineColor(styleColorOptions)
        : WebCore.RenderTheme.singleton().systemColor(.AppleSystemContainerBorder, styleColorOptions)
    #else
    var borderColor = WebCore.RenderTheme.singleton().systemColor(.AppleSystemContainerBorder, styleColorOptions)
    #endif

    let states = WebCore.RenderTheme.singleton().extractControlStyleStatesForRenderer(box)
    if !states.contains(.Enabled) {
        borderColor = borderColor.colorWithAlphaMultipliedBy(0.5)
        backgroundColor = backgroundColor.colorWithAlphaMultipliedBy(0.5)
    }

    var path = WebCore.Path()
    path.addContinuousRoundedRect(rect, cornerRadius, cornerRadius)

    let deviceScaleFactor = box.document().deviceScaleFactor()
    drawShapeWithBorder(
        context,
        deviceScaleFactor,
        path,
        rect,
        backgroundColor,
        borderThicknessForTextBasedControl * usedZoom,
        borderColor
    )

    if controlIsFocusedWithOutlineStyleAutoForVectorBasedControls(box) {
        drawFocusRingForPathForVectorBasedControls(box, paintInfo, rect, path)
    }

    return true
}

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintTextField(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if paintTextAreaOrTextField(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:4987, RenderTheme::paintTextField(box, paintInfo, rect)
        return super.paintTextField(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintTextArea(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if paintTextAreaOrTextField(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5017, RenderTheme::paintTextArea(box, paintInfo, rect)
        return super.paintTextArea(box, paintInfo, rect)
    }
}

// MARK: - Search field

extension WebCore.RenderThemeCocoa {
    #if ENABLE_FORM_CONTROL_REFRESH
    func paintSearchFieldForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let shape = shapeForSearchField(box, rect)
        guard let path = shape.path else {
            return false
        }
        let boundingRect = shape.boundingRect
        let cornerRadius = shape.cornerRadius

        let styleColorOptions = box.styleColorOptions(.Rendering)

        let borderThickness = box[.Style].usedZoom()
        var backgroundColor = box[.Style].usedBackgroundColorResolvingCurrentColor(.Rendering)

        let states = WebCore.RenderTheme.singleton().extractControlStyleStatesForRenderer(box)
        let isEnabled = states.contains(.Enabled)

        #if WTF_PLATFORM_MAC
        let userPrefersContrast = themeMacUserPreferredContrast() == .MoreContrast
        let isDarkMode = styleColorOptions.contains(.UseDarkAppearance)
        var borderColor =
            if userPrefersContrast {
                highContrastOutlineColor(styleColorOptions)
            } else if isDarkMode {
                WebCore.Color.srgba(0, 0, 0, 0)
            } else {
                WebCore.RenderTheme.singleton().systemColor(.AppleSystemQuinaryLabel, styleColorOptions)
            }
        #else
        let userPrefersContrast = false
        var borderColor = WebCore.RenderTheme.singleton().systemColor(.WebkitControlBackground, styleColorOptions)
        #endif
        if !isEnabled {
            backgroundColor = backgroundColor.colorWithAlphaMultipliedBy(0.5)
            if !userPrefersContrast {
                borderColor = borderColor.colorWithAlphaMultipliedBy(0.5)
            }
        }

        if controlIsFocusedWithOutlineStyleAutoForVectorBasedControls(box) {
            drawFocusRingForPathForVectorBasedControls(box, paintInfo, boundingRect, path)
        }

        context.setFillColor(borderColor)
        context.fillPath(path)

        var innerRect = boundingRect
        innerRect.inflate(-borderThickness)

        var innerPath = WebCore.Path()
        innerPath.addContinuousRoundedRect(innerRect, cornerRadius - borderThickness, cornerRadius - borderThickness)

        context.setFillColor(backgroundColor)
        context.fillPath(innerPath)

        return true
    }

    func paintSearchFieldCancelButtonForVectorBasedControls(
        _ box: borrowing WebCore.RenderBox,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if WTF_PLATFORM_MAC
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let glyphSize = WebCore.FloatSize(20.2832, 19.9316)

        var glyphPath = WebCore.Path()
        glyphPath.move(19.9219, 9.96094)
        glyphPath.curve(19.9219, 15.4004, 15.4102, 19.9219, 9.96094, 19.9219)
        glyphPath.curve(4.52148, 19.9219, 0.0, 15.4004, 0.0, 9.96094)
        glyphPath.curve(0.0, 4.51172, 4.51172, 0.0, 9.95117, 0.0)
        glyphPath.curve(15.4004, 0.0, 19.9219, 4.51172, 19.9219, 9.96094)
        glyphPath.closeSubpath()
        glyphPath.move(12.7051, 6.11328)
        glyphPath.line(9.96094, 8.83789)
        glyphPath.line(7.23633, 6.12305)
        glyphPath.curve(7.08008, 5.97656, 6.9043, 5.89844, 6.67969, 5.89844)
        glyphPath.curve(6.23047, 5.89844, 5.87891, 6.24023, 5.87891, 6.69922)
        glyphPath.curve(5.87891, 6.91406, 5.95703, 7.10938, 6.11328, 7.26562)
        glyphPath.line(8.81836, 9.9707)
        glyphPath.line(6.11328, 12.6855)
        glyphPath.curve(5.95703, 12.832, 5.87891, 13.0371, 5.87891, 13.252)
        glyphPath.curve(5.87891, 13.7012, 6.23047, 14.0625, 6.67969, 14.0625)
        glyphPath.curve(6.9043, 14.0625, 7.10938, 13.9844, 7.26562, 13.8281)
        glyphPath.line(9.96094, 11.1133)
        glyphPath.line(12.666, 13.8281)
        glyphPath.curve(12.8125, 13.9844, 13.0176, 14.0625, 13.2422, 14.0625)
        glyphPath.curve(13.7012, 14.0625, 14.0625, 13.7012, 14.0625, 13.252)
        glyphPath.curve(14.0625, 13.0273, 13.9844, 12.8223, 13.8184, 12.6758)
        glyphPath.line(11.1133, 9.9707)
        glyphPath.line(13.8281, 7.25586)
        glyphPath.curve(14.0039, 7.08008, 14.0723, 6.9043, 14.0723, 6.67969)
        glyphPath.curve(14.0723, 6.23047, 13.7109, 5.87891, 13.2617, 5.87891)
        glyphPath.curve(13.0469, 5.87891, 12.8711, 5.94727, 12.7051, 6.11328)
        glyphPath.closeSubpath()

        let paintRect = rect
        let scale = paintRect.width() / glyphSize.width()

        let transform = translatedThenScaledFromIdentity(
            Double(paintRect.center().x() - glyphSize.width() * scale * 0.5),
            Double(paintRect.center().y() - glyphSize.height() * scale * 0.5),
            Double(scale)
        )
        glyphPath.transform(transform)

        // swift-format-ignore: NeverForceUnwrap
        let input = WebCore.dynamicDowncastHTMLInputElement(box.element()!.shadowHost())
        let isEnabled = input.map { !$0.isDisabledFormControl() } ?? true

        let styleColorOptions = box.styleColorOptions(.Rendering)
        let isDarkMode = styleColorOptions.contains(.UseDarkAppearance)

        var fillColor: WebCore.Color
        if themeMacUserPreferredContrast() == .MoreContrast {
            fillColor = highContrastOutlineColor(styleColorOptions)
        } else {
            fillColor = isDarkMode ? WebCore.Color.srgba(161, 161, 161) : WebCore.Color.srgba(76, 76, 76, 216)
            if !isEnabled {
                fillColor = fillColor.colorWithAlphaMultipliedBy(0.5)
            }
        }

        context.setFillColor(fillColor)
        context.fillPath(glyphPath)

        return true
        #else
        return false
        #endif
    }

    func paintSearchFieldDecorationPartForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        let styleColorOptions = box.styleColorOptions(.Rendering)
        let isDarkMode = styleColorOptions.contains(.UseDarkAppearance)

        // swift-format-ignore: NeverForceUnwrap
        let input = WebCore.dynamicDowncastHTMLInputElement(box.element()!.shadowHost())
        let isEnabled = input.map { !$0.isDisabledFormControl() } ?? false

        let colorForDarkMode = WebCore.Color.white
        let colorForLightMode = WebCore.Color.srgba(76, 76, 76)

        #if WTF_PLATFORM_MAC
        // In dark mode, the high contrast color is darker than white, which is what
        // we use if "Increase contrast" was off. To avoid decreasing contrast in this case,
        // only behave as if "Increase contrast" is enabled when not in dark mode.
        let userPrefersContrast =
            themeMacUserPreferredContrast() == .MoreContrast && !isDarkMode
        let hasSearchResults = (input?.maxResults() ?? 0) > 0

        var color =
            userPrefersContrast
            ? highContrastOutlineColor(styleColorOptions) : (isDarkMode ? colorForDarkMode : colorForLightMode)
        #else
        let userPrefersContrast = false
        var color = isDarkMode ? colorForDarkMode : colorForLightMode
        #endif

        if !userPrefersContrast && !isEnabled {
            color = color.colorWithAlphaMultipliedBy(0.5)
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let glyphSize: Float = 73.0

        var glyphPath = WebCore.Path()
        glyphPath.move(29.6875, 59.375)
        glyphPath.curve(35.9863, 59.375, 41.7969, 57.422, 46.6309, 54.0528)
        glyphPath.line(63.9649, 71.3868)
        glyphPath.curve(64.8926, 72.3145, 66.1133, 72.754, 67.3829, 72.754)
        glyphPath.curve(70.1172, 72.754, 72.1191, 70.6544, 72.1191, 67.9688)
        glyphPath.curve(72.1191, 66.6993, 71.6797, 65.4786, 70.7519, 64.5508)
        glyphPath.line(53.5644, 47.3145)
        glyphPath.curve(57.2266, 42.3829, 59.375, 36.2793, 59.375, 29.6875)
        glyphPath.curve(59.375, 13.3301, 46.045, 0.0, 29.6875, 0.0)
        glyphPath.curve(13.3301, 0.0, 0.0, 13.3301, 0.0, 29.6875)
        glyphPath.curve(0.0, 46.045, 13.33, 59.375, 29.6875, 59.375)
        glyphPath.move(29.6875, 52.0997)
        glyphPath.curve(17.4316, 52.0997, 7.2754, 41.9434, 7.2754, 29.6875)
        glyphPath.curve(7.2754, 17.3829, 17.4316, 7.2754, 29.6875, 7.2754)
        glyphPath.curve(41.9922, 7.2754, 52.1, 17.3829, 52.1, 29.6875)
        glyphPath.curve(52.1, 41.9435, 41.9922, 52.0997, 29.6875, 52.0997)

        var magnifyingGlassRect = rect
        #if WTF_PLATFORM_MAC
        if hasSearchResults {
            // We must show a dropdown indicator because the "results" attribute is present on the
            // search input element, and its value is greater than 0. The style adjustment method
            // will have already increased the width of the decoration to make room, so adjust the
            // width of magnifyingGlassRect to keep it a square.
            magnifyingGlassRect.setWidth(magnifyingGlassRect.height())

            let searchFieldDropdownToMainGlyphRatio: Float = 0.6
            let dropdownGlyphWidth = magnifyingGlassRect.width() * searchFieldDropdownToMainGlyphRatio

            var dropdownGlyphRect = rect
            dropdownGlyphRect.setWidth(dropdownGlyphWidth)

            if box.writingMode().isInlineFlipped() {
                magnifyingGlassRect.setX(rect.maxX() - magnifyingGlassRect.width())
            } else {
                dropdownGlyphRect.setX(rect.maxX() - dropdownGlyphWidth)
            }

            let dropdownPath = chevronDownPath()
            let scale = dropdownGlyphRect.width() / dropdownPath.originalSize.width()

            context.save()
            context.translate(
                dropdownGlyphRect.center().x() - dropdownPath.originalSize.width() * scale * 0.5,
                dropdownGlyphRect.center().y() - dropdownPath.originalSize.height() * scale * 0.5
            )
            context.scale(scale)
            context.setFillColor(color)
            context.fillPath(dropdownPath.path)
            context.restore()
        }
        #endif

        let scale = magnifyingGlassRect.width() / glyphSize

        let transform = translatedThenScaledFromIdentity(
            Double(magnifyingGlassRect.center().x() - glyphSize * scale * 0.5),
            Double(magnifyingGlassRect.center().y() - glyphSize * scale * 0.5),
            Double(scale)
        )
        glyphPath.transform(transform)

        context.setFillColor(color)
        context.fillPath(glyphPath)

        return true
    }
    #endif
}

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintSearchField(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintSearchFieldForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5217, RenderTheme::paintSearchField(box, paintInfo, rect)
        return super.paintSearchField(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintSearchFieldCancelButton(
        _ box: borrowing WebCore.RenderBox,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintSearchFieldCancelButtonForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5247, RenderTheme::paintSearchFieldCancelButton(box, paintInfo, rect)
        return super.paintSearchFieldCancelButton(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintSearchFieldDecorationPart(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintSearchFieldDecorationPartForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5267, RenderTheme::paintSearchFieldDecorationPart(box, paintInfo, rect)
        return super.paintSearchFieldDecorationPart(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintSearchFieldResultsDecorationPart(
        _ box: borrowing WebCore.RenderBox,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintSearchFieldDecorationPartForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5287, RenderTheme::paintSearchFieldResultsDecorationPart(box, paintInfo, rect)
        return super.paintSearchFieldResultsDecorationPart(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintSearchFieldResultsButton(
        _ box: borrowing WebCore.RenderBox,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintSearchFieldDecorationPartForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5307, RenderTheme::paintSearchFieldResultsButton(box, paintInfo, rect)
        return super.paintSearchFieldResultsButton(box, paintInfo, rect)
    }
}

// MARK: - Inner spin button

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintInnerSpinButton(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        // C++: RenderThemeCocoa.mm:4963, paintInnerSpinButtonForVectorBasedControls(box, paintInfo, rect)
        if self.paintInnerSpinButtonForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:4967, RenderTheme::paintInnerSpinButton(box, paintInfo, rect)
        return super.paintInnerSpinButton(box, paintInfo, rect)
    }
}

// MARK: - Color well

extension WebCore.RenderThemeCocoa {
    #if ENABLE_FORM_CONTROL_REFRESH
    func paintColorWellSwatchForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if WTF_PLATFORM_IOS_FAMILY
        return false
        #else
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        var inputValueIsOpaque = true
        var primarySwatchColor = box[.Style].usedBackgroundColorResolvingCurrentColor()
        var secondarySwatchColor = primarySwatchColor

        let borderWidth = box[.Style].usedZoom() * 0.5
        var borderOverlayColor = WebCore.Color.srgba(0, 0, 0, 26) // alpha 0.1f

        // swift-format-ignore: NeverForceUnwrap
        if let input = WebCore.dynamicDowncastHTMLInputElement(box.element()!.shadowHost()) {
            if input.alpha() && !input.valueAsColor().isOpaque() {
                inputValueIsOpaque = false
                primarySwatchColor = input.valueAsColor()
                secondarySwatchColor = WebCore.blendSourceOver(.black, primarySwatchColor)
                primarySwatchColor = WebCore.blendSourceOver(.white, primarySwatchColor)
            }

            if input.isDisabledFormControl() {
                primarySwatchColor = primarySwatchColor.colorWithAlphaMultipliedBy(0.5)
                secondarySwatchColor = secondarySwatchColor.colorWithAlphaMultipliedBy(0.5)
                borderOverlayColor = borderOverlayColor.colorWithAlphaMultipliedBy(0.5)
            }
        }

        let radius = min(rect.width(), rect.height()) / 2.0
        let boundingRoundedRect = WebCore.FloatRoundedRect(rect, WebCore.CornerRadii(radius))

        var path = WebCore.Path()
        path.addRoundedRect(boundingRoundedRect)

        context.clipPath(path)
        context.setFillColor(primarySwatchColor)
        context.fillPath(path)

        if !inputValueIsOpaque {
            var trianglePath = WebCore.Path()
            trianglePath.moveTo(rect.minXMaxYCorner())
            trianglePath.addLineTo(rect.maxXMinYCorner())
            trianglePath.addLineTo(rect.minXMinYCorner())
            trianglePath.addLineTo(rect.minXMaxYCorner())

            context.setFillColor(secondarySwatchColor)
            context.fillPath(trianglePath)
        }

        context.setStrokeColor(borderOverlayColor)
        context.setStrokeThickness(borderWidth * 2)
        context.strokePath(path)

        return true
        #endif
    }
    #endif
}

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintColorWellSwatch(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintColorWellSwatchForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:4927, RenderTheme::paintColorWellSwatch(box, paintInfo, rect)
        return super.paintColorWellSwatch(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintColorWellDecorations(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) {
        #if ENABLE_FORM_CONTROL_REFRESH
        // C++: RenderThemeCocoa.mm:4943, paintColorWellDecorationsForVectorBasedControls(box, paintInfo, rect)
        if self.paintColorWellDecorationsForVectorBasedControls(box, paintInfo, rect) {
            return
        }
        #endif

        // C++: RenderThemeCocoa.mm:4947, RenderTheme::paintColorWellDecorations(box, paintInfo, rect)
        super.paintColorWellDecorations(box, paintInfo, rect)
    }
}

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintColorWell(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        // C++: RenderThemeCocoa.mm:4933, paintColorWellForVectorBasedControls(box, paintInfo, rect)
        if self.paintColorWellForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:4937, RenderTheme::paintColorWell(box, paintInfo, rect)
        return super.paintColorWell(box, paintInfo, rect)
    }
}

// MARK: - Meter

#if ENABLE_FORM_CONTROL_REFRESH
extension WebCore.RenderThemeCocoa {
    func paintMeterForVectorBasedControls(
        _ renderer: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        let renderer = copy renderer
        if !formControlRefreshEnabled(renderer) {
            return false
        }

        guard let renderMeter = WebCore.dynamicDowncastRenderMeter(renderer) else {
            return true
        }

        // swift-format-ignore: NeverForceUnwrap
        let element = renderMeter.meterElement()!

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let cornerRadius = min(rect.width(), rect.height()) / 2
        var roundedFillRect = WebCore.FloatRoundedRect(rect, WebCore.CornerRadii(cornerRadius))

        let styleColorOptions = renderer.styleColorOptions(.Rendering)
        let isHorizontalWritingMode = renderer.writingMode().isHorizontal()

        #if WTF_PLATFORM_MAC
        let userPrefersContrast = themeMacUserPreferredContrast() == .MoreContrast
        let boundingRoundedRect = roundedFillRect
        if userPrefersContrast {
            context.save()
        } else {
            context.fillRoundedRect(roundedFillRect, self.systemColor(.WebkitControlBackground, styleColorOptions))
        }
        #endif

        roundedFillRect.inflateWithRadii(-WebCore.nativeControlBorderInlineSizeForVectorBasedControls)
        context.fillRoundedRect(roundedFillRect, self.systemColor(WebCore.cssValueForProgressAndMeterTrackColor, styleColorOptions))

        context.clipRoundedRect(roundedFillRect)

        var fillRect = rect
        fillRect.inflate(-WebCore.nativeControlBorderInlineSizeForVectorBasedControls)

        let fillRectInlineSize = isHorizontalWritingMode ? fillRect.width() : fillRect.height()
        let gaugeInlineOffset = Float(Double(fillRectInlineSize) * (element.valueRatio() - 1))
        var gaugeRegionPosition = WebCore.FloatSize(gaugeInlineOffset, 0)

        if !isHorizontalWritingMode {
            gaugeRegionPosition = gaugeRegionPosition.transposedSize()
        }

        if renderer.writingMode().isInlineFlipped() {
            gaugeRegionPosition = WebCore.FloatSize(-gaugeRegionPosition.width(), -gaugeRegionPosition.height())
        }

        fillRect.move(gaugeRegionPosition.width(), gaugeRegionPosition.height())
        roundedFillRect.setRect(fillRect)

        let colorCSSValueID: WebCore.CSSValueID =
            switch element.gaugeRegion() {
            case .Optimum:
                .AppleSystemGreen
            case .Suboptimal:
                .AppleSystemYellow
            case .EvenLessGood:
                .AppleSystemRed
            @unknown default:
                .Invalid
            }

        context.fillRoundedRect(roundedFillRect, self.systemColor(colorCSSValueID, styleColorOptions))

        #if WTF_PLATFORM_MAC
        if userPrefersContrast {
            var gaugePath = WebCore.Path()
            var boundingPath = WebCore.Path()
            gaugePath.addRoundedRect(roundedFillRect)
            boundingPath.addRoundedRect(boundingRoundedRect)

            drawHighContrastOutline(context, gaugePath, styleColorOptions)
            context.restore()
            drawHighContrastOutline(context, boundingPath, styleColorOptions)
            return true
        }
        #endif

        return true
    }
}
#endif

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintMeter(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintMeterForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5107, RenderTheme::paintMeter(box, paintInfo, rect)
        return super.paintMeter(box, paintInfo, rect)
    }
}

// MARK: - Progress bar

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintProgressBar(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        // C++: RenderThemeCocoa.mm:5143, paintProgressBarForVectorBasedControls(box, paintInfo, rect)
        if self.paintProgressBarForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5147, RenderTheme::paintProgressBar(box, paintInfo, rect)
        return super.paintProgressBar(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func animationRepeatIntervalForProgressBar(_ renderer: borrowing WebCore.RenderProgress) -> WTF.Seconds {
        renderer.page().preferredRenderingUpdateInterval()
    }
}

// MARK: - Slider

#if ENABLE_FORM_CONTROL_REFRESH
private let defaultSliderThumbWidth: Float = 24
private let defaultSliderThumbHeight: Float = 16
private let sliderThumbSize = WebCore.FloatSize(24, 16)

extension WebCore.RenderThemeCocoa {
    func adjustSliderThumbSizeForVectorBasedControls(
        _ style: WebCore.LentComputedStyle,
        _ element: WebCore.Element?
    ) -> Bool {
        if !formControlRefreshEnabled(element) {
            return false
        }

        let appearance = style.pointee.usedAppearance()
        let hasHorizontalThumbAppearance = appearance == .SliderThumbHorizontal
        let hasVerticalThumbAppearance = appearance == .SliderThumbVertical

        if !hasHorizontalThumbAppearance && !hasVerticalThumbAppearance {
            return true
        }

        let isVertical = style.writingMode().isVertical() || hasVerticalThumbAppearance

        let sliderThumbWidthForLayout = isVertical ? defaultSliderThumbHeight : defaultSliderThumbWidth
        let sliderThumbHeightForLayout = isVertical ? defaultSliderThumbWidth : defaultSliderThumbHeight

        let usedZoom = usedZoomForComputedStyle(style.pointee)

        // Enforce a 24x16 size (16x24 in vertical mode) if no size is provided.
        if style.width().isSizingKeywordOrAuto() || style.height().isAuto() {
            style.setWidth(WebCore.Style.PreferredSize.fixed(sliderThumbWidthForLayout * usedZoom))
            style.setHeight(WebCore.Style.PreferredSize.fixed(sliderThumbHeightForLayout * usedZoom))
        }

        return true
    }

    func adjustSliderThumbStyleForVectorBasedControls(
        _ style: WebCore.LentComputedStyle,
        _ element: WebCore.Element?
    ) -> Bool {
        if !formControlRefreshEnabled(element) {
            return false
        }

        self.adjustSliderThumbStyleThroughBase(style, element)
        style.setBoxShadowNone()

        return true
    }

    func paintSliderThumbForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        let sliderThumbShape = shapeForSliderThumb(box, rect)
        guard let sliderThumbPath = sliderThumbShape.path else {
            return false
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        var thumbColor = WebCore.Color.white

        #if WTF_PLATFORM_MAC
        let states = self.extractControlStyleStatesForRenderer(box)
        let styleColorOptions = box.styleColorOptions(.Rendering)

        if states.contains(.Pressed) {
            thumbColor = Self.colorWithContrastOverlayForSwift(thumbColor, styleColorOptions, 0.08)
        }
        #endif

        // This is the shadow used for the native slider thumb on iOS. Here, it is used on macOS
        // as well to improve contrast against light backgrounds.
        let innerShadowOffset = WebCore.FloatSize(0, 0)
        let firstShadowColor = WebCore.GraphicsContextSwiftBridge.displayP3Color(0, 0, 0, 0.24)
        let innerShadowBlur = sliderThumbShadowRadius * box[.Style].usedZoom()

        context.setDropShadow(innerShadowOffset, innerShadowBlur, firstShadowColor)
        context.setFillColor(thumbColor)
        context.fillPath(sliderThumbPath)

        #if WTF_PLATFORM_MAC
        if themeMacUserPreferredContrast() == .MoreContrast {
            drawHighContrastOutline(context, sliderThumbPath, styleColorOptions)
            return true
        }
        #endif

        return true
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func paintSliderTicksForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect,
        _ isThumbVisible: Bool,
        _ tickColorOn: WebCore.Color,
        _ tickColorOff: WebCore.Color
    ) {
        // FIXME: RenderTheme{Mac,IOS}::sliderTickSize() and RenderThemeIOS{Mac,IOS}::sliderTickOffsetFromTrackCenter() need to be updated.
        let box = copy box

        guard let input = WebCore.dynamicDowncastHTMLInputElement(box.element()), input.isRangeControl() else {
            return
        }

        let tickValues = WebCore.formControlsSliderTickValues(input)

        let minimum = input.minimum()
        let maximum = input.maximum()
        if minimum >= maximum {
            return
        }

        let usedZoom = box[.Style].usedZoom()
        let tickLength = WebCore.tickLengthForVectorBasedControls * Double(usedZoom)

        var tickRect = WebCore.FloatRect(0, 0, Float(tickLength), Float(tickLength))

        let isHorizontal = box[.Style].usedAppearance() == .SliderHorizontal
        if isHorizontal {
            tickRect.setY(rect.center().y() - tickRect.height() / 2)
        } else {
            tickRect.setX(rect.center().x() - tickRect.width() / 2)
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        let value = input.valueAsNumber()

        let isInlineFlipped =
            (!isHorizontal && box.writingMode().isHorizontal()) || box.writingMode().isInlineFlipped()
        var layoutRectForTicks = rect

        let tickMargin: Double =
            isThumbVisible
            ? Double(sliderThumbSize.width() / 2 * usedZoom) - tickLength / 2
            : 0

        if isHorizontal {
            layoutRectForTicks.setWidth(Float(Double(rect.width()) - tickMargin * 2))
            layoutRectForTicks.setHeight(Float(tickLength))
            layoutRectForTicks.setX(Float(Double(rect.x()) + tickMargin))
            layoutRectForTicks.setY(rect.center().y() - tickRect.height() / 2)
        } else {
            layoutRectForTicks.setWidth(Float(tickLength))
            layoutRectForTicks.setHeight(Float(Double(rect.height()) - tickMargin * 2))
            layoutRectForTicks.setX(rect.center().x() - tickRect.width() / 2)
            layoutRectForTicks.setY(Float(Double(rect.y()) + tickMargin))
        }

        let alpha: Float = WebCore.RenderTheme.singleton().isEnabled(box) ? 1 : Float(WebCore.kDisabledControlAlpha)

        for optionValue in tickValues {
            let tickFraction = (optionValue - minimum) / (maximum - minimum)
            let tickRatio = isInlineFlipped ? 1.0 - tickFraction : tickFraction

            // Don't draw ticks if they're associated with the max or min value since they would be
            // partially clipped by the rounded border of the track.
            if !isThumbVisible
                && (WTF.areEssentiallyEqual(tickRatio, 0.0, Double.ulpOfOne)
                    || WTF.areEssentiallyEqual(tickRatio, 1.0, Double.ulpOfOne))
            {
                continue
            }

            if isHorizontal {
                tickRect.setX(
                    Float(
                        Double(layoutRectForTicks.x())
                            + tickRatio * Double(layoutRectForTicks.width() - tickRect.width())
                    )
                )
            } else {
                tickRect.setY(
                    Float(
                        Double(layoutRectForTicks.y())
                            + tickRatio * Double(layoutRectForTicks.height() - tickRect.height())
                    )
                )
            }

            // Snap the tick to device pixels along the sliding axis so that it lines up with the slider thumb,
            // but keep the width and height equal so that it remains a circle.
            let deviceScaleFactor = box.document().deviceScaleFactor()
            tickRect = WebCore.snapRectToDevicePixels(WebCore.LayoutRect(tickRect), deviceScaleFactor)

            if isHorizontal {
                tickRect.setHeight(tickRect.width())
            } else {
                tickRect.setWidth(tickRect.height())
            }

            let tickColor = (value >= optionValue) ? tickColorOn : tickColorOff
            context.setFillColor(tickColor.colorWithAlphaMultipliedBy(alpha))
            context.fillEllipse(tickRect)
        }
    }
}
#endif

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeCocoaAdjustSliderThumbSize(
    _ self: borrowing WebCore.RenderThemeCocoa,
    _ style: WebCore.LentComputedStyle,
    _ element: WebCore.Element?
) {
    #if ENABLE_FORM_CONTROL_REFRESH
    if self.adjustSliderThumbSizeForVectorBasedControls(style, element) {
        return
    }
    #endif
    self.adjustSliderThumbSizeThroughBase(style, element)
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeCocoaAdjustSliderThumbStyle(
    _ self: borrowing WebCore.RenderThemeCocoa,
    _ style: WebCore.LentComputedStyle,
    _ element: WebCore.Element?
) {
    #if ENABLE_FORM_CONTROL_REFRESH
    if self.adjustSliderThumbStyleForVectorBasedControls(style, element) {
        return
    }
    #endif
    self.adjustSliderThumbStyleThroughBase(style, element)
}

extension WebCore.RenderThemeCocoa {
    fileprivate func adjustSliderThumbSizeThroughBase(_ style: WebCore.LentComputedStyle, _ element: WebCore.Element?) {
        super.adjustSliderThumbSize(&style.pointee, element)
    }

    fileprivate func adjustSliderThumbStyleThroughBase(_ style: WebCore.LentComputedStyle, _ element: WebCore.Element?) {
        super.adjustSliderThumbStyle(&style.pointee, element)
    }
}

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintSliderThumb(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintSliderThumbForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5197, RenderTheme::paintSliderThumb(box, paintInfo, rect)
        return super.paintSliderThumb(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintSliderTrack(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        // C++: RenderThemeCocoa.mm:5163, paintSliderTrackForVectorBasedControls(box, paintInfo, rect)
        if self.paintSliderTrackForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5167, RenderTheme::paintSliderTrack(box, paintInfo, rect)
        return super.paintSliderTrack(box, paintInfo, rect)
    }
}

// MARK: - List button

#if ENABLE_FORM_CONTROL_REFRESH
private func chevronDownHeavyPath() -> WebCore.PathWithSize {
    var path = WebCore.Path()
    path.move(23.3276, 29.3797)
    path.curve(24.7296, 29.3648, 25.8389, 28.8572, 26.9607, 27.7263)
    path.line(45.3978, 8.84645)
    path.curve(46.2464, 8.01279, 46.6403, 7.02179, 46.6403, 5.8333)
    path.curve(46.6403, 3.39662, 44.6664, 1.42275, 42.2848, 1.42275)
    path.curve(41.0906, 1.42275, 39.971, 1.90157, 39.0627, 2.83507)
    path.line(22.4048, 20.0803)
    path.line(24.3147, 20.0803)
    path.line(7.58784, 2.83507)
    path.curve(6.68419, 1.93141, 5.5692, 1.42275, 4.35547, 1.42275)
    path.curve(1.95895, 1.42275, 0, 3.39662, 0, 5.8333)
    path.curve(0, 7.00687, 0.413432, 7.99787, 1.22756, 8.85106)
    path.line(19.6945, 27.7309)
    path.curve(20.8405, 28.8722, 21.9554, 29.3797, 23.3276, 29.3797)
    return WebCore.PathWithSize(path: path, originalSize: WebCore.FloatSize(47.0114, 29.3797))
}

private func listButtonIndicatorSize(_ controlSize: WebCore.ControlSize) -> WebCore.FloatSize {
    switch controlSize {
    case .Micro, .Mini:
        return WebCore.FloatSize(8.5, 5)
    case .Small, .Medium:
        return WebCore.FloatSize(9.5, 5.5)
    case .Large, .ExtraLarge:
        return WebCore.FloatSize(11, 7)
    @unknown default:
        fatalError("Unknown control size")
    }
}

private func listButtonIndicatorPath(_ controlSize: WebCore.ControlSize) -> WebCore.PathWithSize {
    switch controlSize {
    case .Micro, .Mini, .Small, .Medium:
        return chevronDownHeavyPath()
    case .Large, .ExtraLarge:
        return WebCore.RenderThemeCocoa.chevronDownBoldPathForSwift()
    @unknown default:
        fatalError("Unknown control size")
    }
}

extension WebCore.RenderThemeCocoa {
    func paintListButtonForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        guard let renderBox = WebCore.dynamicDowncastRenderBox(box) else {
            return true
        }

        // swift-format-ignore: NeverForceUnwrap
        if WebCore.formControlsShadowHostUsedAppearance(box.element()!) == .None {
            return false
        }

        let context = paintInfo.lentContext()
        context.save()
        defer { context.restore() }

        // Our paint rect includes the content, padding, and border. Find
        // the rect for just the content so that we don't paint into the
        // padding area. We can't use RenderBox::absoluteContentBoxRect()
        // here because it is inaccurate when transforms are applied.
        var contentRect = rect
        let contentBox = renderBox.contentBoxRect()
        contentRect.moveBy(WebCore.FloatPoint(contentBox.location().x().toFloat(), contentBox.location().y().toFloat()))
        contentRect.setSize(WebCore.FloatSize(contentBox.size().width().toFloat(), contentBox.size().height().toFloat()))

        #if WTF_PLATFORM_IOS_FAMILY
        if WebCore.formControlsStyleHasDataOrNoContent(box[.Style]) {
            return true
        }
        #endif

        let usedZoom = box[.Style].usedZoom()
        let isVertical = box.writingMode().isVertical()

        let blockLength = isVertical ? contentRect.width() : contentRect.height()
        let controlSize = listButtonControlSizeForBlockSize(blockLength / usedZoom)

        let states = self.extractControlStyleStatesForRenderer(box)
        let isEnabled = states.contains(.Enabled)
        let isPressed = states.contains(.Pressed)

        let styleColorOptions = box.styleColorOptions(.Rendering)

        #if WTF_PLATFORM_MAC
        let effectiveCornerRadius = listButtonCornerRadius(controlSize) * usedZoom
        var backgroundColor = self.systemColor(.AppleSystemQuaternaryLabel, styleColorOptions)
        #endif

        var indicatorColor = self.systemColor(.AppleSystemLabel, styleColorOptions)

        if !isEnabled {
            indicatorColor = indicatorColor.colorWithAlphaMultipliedBy(Float(WebCore.kDisabledControlAlpha))
            #if WTF_PLATFORM_MAC
            backgroundColor = backgroundColor.colorWithAlphaMultipliedBy(Float(WebCore.kDisabledControlAlpha))
            #endif
        } else if isPressed {
            indicatorColor = WebCore.RenderThemeCocoa.platformAdjustedColorForPressedStateForSwift(indicatorColor, styleColorOptions)
            #if WTF_PLATFORM_MAC
            backgroundColor = WebCore.RenderThemeCocoa.platformAdjustedColorForPressedStateForSwift(backgroundColor, styleColorOptions)
            #endif
        }

        #if WTF_PLATFORM_MAC
        var backgroundPath = WebCore.Path()
        backgroundPath.addContinuousRoundedRect(contentRect, effectiveCornerRadius, effectiveCornerRadius)

        context.setFillColor(backgroundColor)
        context.fillPath(backgroundPath)

        if themeMacUserPreferredContrast() == .MoreContrast {
            drawHighContrastOutline(context, backgroundPath, styleColorOptions)
        }
        #endif

        var chevronRect = contentRect
        let indicatorSize = listButtonIndicatorSize(controlSize)
        chevronRect.setSize(WebCore.FloatSize(indicatorSize.width() * usedZoom, indicatorSize.height() * usedZoom))
        chevronRect.move(
            contentRect.width() * 0.5 - chevronRect.width() * 0.5,
            contentRect.height() * 0.5 - chevronRect.height() * 0.5
        )

        let indicatorPath = listButtonIndicatorPath(controlSize)
        let scale = chevronRect.width() / indicatorPath.originalSize.width()

        let center = chevronRect.center()
        context.translate(
            center.x() - indicatorPath.originalSize.width() * scale * 0.5,
            center.y() - indicatorPath.originalSize.height() * scale * 0.5
        )
        context.scale(scale)
        context.setFillColor(indicatorColor)
        context.fillPath(indicatorPath.path)

        return true
    }
}
#endif

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintListButton(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintListButtonForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5127, RenderTheme::paintListButton(box, paintInfo, rect)
        return super.paintListButton(box, paintInfo, rect)
    }
}

// MARK: - Menu list and menu list button

extension WebCore.RenderThemeCocoa {
    #if ENABLE_FORM_CONTROL_REFRESH
    func paintMenuListForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if WTF_PLATFORM_IOS_FAMILY
        return false
        #else
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        _ = self.paintButtonForVectorBasedControls(box, paintInfo, rect)
        // C++: RenderThemeCocoa.mm:3260, paintMenuListButtonDecorationsForVectorBasedControls(box, paintInfo, rect)
        _ = self.paintMenuListButtonDecorationsForVectorBasedControls(box, paintInfo, rect)
        return true
        #endif
    }

    func paintMenuListButtonForVectorBasedControls(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if WTF_PLATFORM_MAC
        return false
        #else
        let box = copy box
        if !formControlRefreshEnabled(box) {
            return false
        }

        // Unlike most other controls, a select or select-multiple control that has devolved will
        // not have its used appearance set to none, resulting in this paint method still being called.
        // This is done in order to retain the control's decorations. Return false in this scenario to
        // indicate that we need the CSS background and border painted, still.
        if WebCore.LentConstComputedStyle(box[.Style]).nativeAppearanceDisabled() {
            return false
        }

        _ = self.paintButtonForVectorBasedControls(box, paintInfo, rect)
        // C++: RenderThemeCocoa.mm:3290, paintMenuListButtonDecorationsForVectorBasedControls(box, paintInfo, rect)
        _ = self.paintMenuListButtonDecorationsForVectorBasedControls(box, paintInfo, rect)

        return true
        #endif
    }

    #endif
}

extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func paintMenuList(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintMenuListForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5047, RenderTheme::paintMenuList(box, paintInfo, rect)
        return super.paintMenuList(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintMenuListButtonDecorations(
        _ box: borrowing WebCore.RenderBox,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) {
        #if ENABLE_FORM_CONTROL_REFRESH
        // C++: RenderThemeCocoa.mm:5073, paintMenuListButtonDecorationsForVectorBasedControls(box, paintInfo, rect)
        if self.paintMenuListButtonDecorationsForVectorBasedControls(box, paintInfo, rect) {
            return
        }
        #endif

        // C++: RenderThemeCocoa.mm:5077, RenderTheme::paintMenuListButtonDecorations(box, paintInfo, rect)
        super.paintMenuListButtonDecorations(box, paintInfo, rect)
    }

    @cxx
    @implementation
    public override func paintMenuListButton(
        _ box: borrowing WebCore.RenderElement,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.FloatRect
    ) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if self.paintMenuListButtonForVectorBasedControls(box, paintInfo, rect) {
            return false
        }
        #endif

        // C++: RenderThemeCocoa.mm:5087, RenderTheme::paintMenuListButton(box, paintInfo, rect)
        return super.paintMenuListButton(box, paintInfo, rect)
    }
}

// MARK: - Media controls

#if ENABLE_VIDEO
extension WebCore.RenderThemeCocoa {
    @cxx
    @implementation
    public override func mediaControlsBase64StringForIconNameAndType(
        _ iconName: WTF.String,
        _ iconType: WTF.String
    ) -> WTF.String {
        let bundle = Bundle(for: WebCoreRenderThemeBundle.self)
        let iconNameString: Swift.String? = iconName.createNSString().get()
        let iconTypeString: Swift.String? = iconType.createNSString().get()
        guard
            let path = bundle.path(
                forResource: iconNameString,
                ofType: iconTypeString,
                inDirectory: "modern-media-controls/images"
            ),
            let data = NSData(contentsOfFile: path)
        else {
            return WTF.String()
        }
        return WTF.String(data.base64EncodedString(options: []) as NSString?)
    }

    @cxx
    @implementation
    public override func mediaControlsImageDataForIconNameAndType(
        _ iconName: WTF.String,
        _ iconType: WTF.String
    ) -> FormControlsSharedBufferPtr {
        let bundle = Bundle(for: WebCoreRenderThemeBundle.self)
        let iconNameString: Swift.String? = iconName.createNSString().get()
        let iconTypeString: Swift.String? = iconType.createNSString().get()
        let path = bundle.path(
            forResource: iconNameString,
            ofType: iconTypeString,
            inDirectory: "modern-media-controls/images"
        )
        let data: NSData? = path.flatMap { NSData(contentsOfFile: $0) }
        let buffer = WebCore.SharedBuffer.create(data)
        return FormControlsSharedBufferPtr(buffer.ptr())
    }
}
#endif // ENABLE_VIDEO
