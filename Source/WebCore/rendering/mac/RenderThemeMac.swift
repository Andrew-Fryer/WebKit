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

#if WTF_PLATFORM_MAC

internal import WebCore_Private.Core.Color
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.HTMLElement
internal import WebCore_Private.Core.IntRect
internal import WebCore_Private.Core.IntSize
internal import WebCore_Private.Core.LayoutSize
internal import WebCore_Private.Core.PaintInfo
internal import WebCore_Private.Core.PopupMenuStyle
internal import WebCore_Private.Core.RenderAttachment
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderElement
internal import WebCore_Private.Core.RenderMeter
internal import WebCore_Private.Core.RenderProgress
internal import WebCore_Private.Core.RenderThemeMac
internal import WebCore_Private.Core.StyleAppearance

internal import AppKit
internal import WebCore_Private.Core.ColorCocoa
internal import WebCore_Private.Core.ColorMac
internal import WebCore_Private.Core.GraphicsContext
internal import WebCore_Private.Core.RenderTheme
internal import WebCore_Private.Core.Settings
internal import WebCore_Private.Core.StyleColorOptions
internal import pal.spi.mac.NSSpellCheckerSPI

internal import WebCore_Private.Core.StylePreferredSize
internal import WebCore_Private.Core.AttachmentLayout
internal import WebCore_Private.Core.WritingMode

/// LocalDefaultSystemAppearance (platform/mac/LocalDefaultSystemAppearance.mm:37-57) as a scope: the dark or light
/// Aqua appearance is current while `body` runs, the saved one after.
///
/// Same precedent as MacControlPainter.swift:2580 (private there).
private func withLocalDefaultSystemAppearance<T>(_ usesDarkAppearance: Bool, _ body: () -> T) -> T {
    guard let appearance = NSAppearance(named: usesDarkAppearance ? .darkAqua : .aqua) else {
        return body()
    }
    var result: T?
    appearance.performAsCurrentDrawingAppearance {
        result = body()
    }
    guard let result else {
        fatalError("performAsCurrentDrawingAppearance did not run its block")
    }
    return result
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeMacCanPaint(
    _ self: borrowing WebCore.RenderThemeMac,
    _ paintInfo: WebCore.PaintInfoView,
    _ formControlRefreshEnabled: Bool,
    _ appearance: WebCore.StyleAppearance
) -> Bool {
    switch appearance {
    #if ENABLE_ATTACHMENT_ELEMENT
    case .Attachment, .BorderlessAttachment:
        return true
    #endif
    #if ENABLE_APPLE_PAY
    case .ApplePayButton:
        return true
    #endif
    #if ENABLE_SERVICE_CONTROLS
    case .ImageControlsButton:
        return true
    #endif
    case .Button, .Checkbox, .ColorWell, .ColorWellSwatch, .ColorWellSwatchOverlay, .ColorWellSwatchWrapper,
        .DefaultButton, .InnerSpinButton, .Listbox, .Menulist, .MenulistButton, .Meter, .ProgressBar, .Radio,
        .PushButton, .SearchField, .SearchFieldDecoration, .SearchFieldCancelButton, .SearchFieldResultsButton,
        .SearchFieldResultsDecoration, .SliderThumbHorizontal, .SliderThumbVertical, .SliderHorizontal,
        .SliderVertical, .Switch, .SquareButton, .TextArea, .TextField:
        return true
    #if ENABLE_FORM_CONTROL_REFRESH
    case .ListButton:
        return formControlRefreshEnabled
    #endif
    default:
        break
    }
    // C++: paintInfo.context().hasPlatformContext() (RenderThemeMac.mm:220); LentGraphicsContext helper.
    return paintInfo.lentContext().hasPlatformContext()
}

extension WebCore.RenderThemeMac {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func canCreateControlPartForRenderer(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if renderer.settings().formControlRefreshEnabled() {
            // The C++'s qualified RenderThemeCocoa:: call; this RenderThemeCocoa.swift method is not virtual.
            return self.canCreateControlPartForRendererForVectorBasedControls(renderer)
        }
        #endif

        switch renderer[.Style].usedAppearance() {
        case .Button, .Checkbox, .ColorWell, .DefaultButton, .InnerSpinButton, .Menulist, .Meter, .ProgressBar,
            .PushButton, .Radio, .SearchField, .SearchFieldCancelButton, .SearchFieldResultsButton,
            .SearchFieldResultsDecoration, .SliderThumbHorizontal, .SliderThumbVertical, .SliderHorizontal,
            .SliderVertical, .SquareButton, .Switch:
            return true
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

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func canCreateControlPartForBorderOnly(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if renderer.settings().formControlRefreshEnabled() {
            return self.canCreateControlPartForBorderOnlyForVectorBasedControls(renderer)
        }
        #endif

        switch renderer[.Style].usedAppearance() {
        case .Listbox, .TextArea, .TextField:
            return true
        default:
            return false
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func canCreateControlPartForDecorations(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        #if ENABLE_FORM_CONTROL_REFRESH
        if renderer.settings().formControlRefreshEnabled() {
            return self.canCreateControlPartForDecorationsForVectorBasedControls(renderer)
        }
        #endif

        return renderer[.Style].usedAppearance() == .MenulistButton
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func baselinePosition(_ renderer: borrowing WebCore.RenderBox) -> Int32 {
        let renderer = copy renderer
        let appearance = renderer[.Style].usedAppearance()
        let baseline = super.baselinePosition(renderer) // C++: RenderThemeMac.mm:292
        if (appearance == .Checkbox || appearance == .Radio) && renderer.isHorizontalWritingMode() {
            // C++ subtracts a float (2 * usedZoom()) from the int and converts back on return.
            return Int32(saturating: Float(baseline) - 2 * renderer[.Style].usedZoom())
        }
        return baseline
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformActiveSelectionBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.selectedTextBackgroundColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformInactiveSelectionBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.unemphasizedSelectedTextBackgroundColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func transformSelectionBackgroundColor(
        _ color: WebCore.Color,
        _ options: FormControlsStyleColorOptionSet
    ) -> WebCore.Color {
        if options.contains(.UseDarkAppearance) {
            // Use an alpha value that is similar to results from blendWithWhite() on light colors.
            let darkAppearanceAlpha: Float = 0.8
            return !color.isOpaque() ? color : color.colorWithAlpha(darkAppearanceAlpha)
        }
        return super.transformSelectionBackgroundColor(color, options) // C++: RenderThemeMac.mm:330
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func supportsSelectionForegroundColors(_ options: FormControlsStyleColorOptionSet) -> Bool {
        options.contains(.UseDarkAppearance)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformActiveSelectionForegroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        guard options.contains(.UseDarkAppearance) else { return WebCore.Color() }
        return withLocalDefaultSystemAppearance(true) {
            WebCore.colorFromCocoaColor(NSColor.selectedTextColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformInactiveSelectionForegroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        guard options.contains(.UseDarkAppearance) else { return WebCore.Color() }
        return withLocalDefaultSystemAppearance(true) {
            WebCore.colorFromCocoaColor(NSColor.unemphasizedSelectedTextColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformActiveListBoxSelectionBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.selectedContentBackgroundColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformInactiveListBoxSelectionBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.unemphasizedSelectedContentBackgroundColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformActiveListBoxSelectionForegroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.alternateSelectedControlTextColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformInactiveListBoxSelectionForegroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.unemphasizedSelectedTextColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformFocusRingColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        // The free WebCore::usesTestModeFocusRingColor() (ColorMac.h:39) is what the private
        // RenderThemeMac::usesTestModeFocusRingColor() (RenderThemeMac.mm:801) returns.
        if WebCore.usesTestModeFocusRingColor() {
            return WebCore.oldAquaFocusRingColor()
        }
        if !options.contains(.UseSystemAppearance) {
            // defaultFocusRingColor (RenderThemeMac.mm:198, which pins these values): hardcoded to avoid exposing a
            // user appearance preference to the web for fingerprinting.
            let color =
                options.contains(.UseDarkAppearance)
                ? WebCore.Color.srgba(26, 169, 255)
                : WebCore.Color.srgba(0, 103, 244)
            return color.semanticColor()
        }
        return withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            // The color is expected to be opaque, since CoreGraphics will apply opacity when drawing (because
            // opacity is normally animated).
            WebCore.colorFromCocoaColor(NSColor.keyboardFocusIndicatorColor).opaqueColor()
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformTextSearchHighlightColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.findHighlightColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformAnnotationHighlightBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        // FIXME: expose the real value from AppKit.
        WebCore.Color.srgba(255, 238, 190)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformDefaultButtonTextColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
            WebCore.colorFromCocoaColor(NSColor.alternateSelectedControlTextColor)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func platformAutocorrectionReplacementMarkerColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        #if HAVE_AUTOCORRECTION_ENHANCEMENTS
        if NSSpellChecker.responds(to: #selector(NSSpellChecker.correctionIndicatorUnderlineColor)) {
            return withLocalDefaultSystemAppearance(options.contains(.UseDarkAppearance)) {
                WebCore.colorFromCocoaColor(NSSpellChecker.correctionIndicatorUnderlineColor())
            }
        }
        #endif
        return super.platformAutocorrectionReplacementMarkerColor(options) // C++: RenderThemeMac.mm:426
    }
}

// The control-size tables and the inflate and size helpers. The tables are indexed by NSControlSize's raw value
// (regular 0, small 1, mini 2, large 3), as in the C++; margins are top, right, bottom, left. Members of
// RenderThemeMac because supportsLargeFormControls() is. The size tables copy RenderThemeMac.mm's (function-local
// statics do not import), which pins each with a static_assert.

typealias MacControlPixelSize = (width: Int32, height: Int32)

extension NSControl.ControlSize {
    var tableIndex: Int { Int(rawValue) }
}

// Popup button
let popupButtonSizes: [MacControlPixelSize] = [(0, 21), (0, 18), (0, 15), (0, 24)]

func popupButtonMargins(_ size: NSControl.ControlSize) -> [Int32] {
    let margins: [[Int32]] = [[0, 3, 1, 3], [0, 3, 2, 3], [0, 1, 0, 1], [0, 6, 2, 6]]
    return margins[size.tableIndex]
}

// Checkboxes and radio buttons
let checkboxSizes: [MacControlPixelSize] = [(14, 14), (12, 12), (10, 10), (16, 16)]

func checkboxMargins(_ controlSize: NSControl.ControlSize) -> [Int32] {
    let margins: [[Int32]] = [[2, 2, 2, 2], [2, 1, 2, 1], [0, 0, 1, 0], [2, 2, 2, 2]]
    return margins[controlSize.tableIndex]
}

func radioMargins(_ controlSize: NSControl.ControlSize) -> [Int32] {
    let margins: [[Int32]] = [[1, 0, 1, 2], [1, 1, 2, 1], [0, 0, 1, 1], [1, 0, 1, 2]]
    return margins[controlSize.tableIndex]
}

// Buttons really only constrain height. They respect width.
let buttonSizes: [MacControlPixelSize] = [(0, 20), (0, 16), (0, 13), (0, 28)]

func buttonMargins(_ controlSize: NSControl.ControlSize) -> [Int32] {
    let margins: [[Int32]] = [[5, 7, 7, 7], [4, 6, 7, 6], [1, 2, 2, 2], [6, 6, 6, 6]]
    return margins[controlSize.tableIndex]
}

// Stepper
let stepperSizes: [MacControlPixelSize] = [(19, 27), (15, 22), (13, 15), (19, 27)]

// Switch
let switchSizes: [MacControlPixelSize] = [(38, 22), (32, 18), (26, 15), (38, 22)]

func visualSwitchMargins(_ controlSize: NSControl.ControlSize, _ isVertical: Bool) -> [Int32] {
    let switchMarginsNonMini: [Int32] = [2, 2, 1, 2]
    let switchMarginsMini: [Int32] = [1, 1, 0, 1]
    let switchMarginsNonMiniVertical: [Int32] = [
        switchMarginsNonMini[3], switchMarginsNonMini[0], switchMarginsNonMini[1], switchMarginsNonMini[2],
    ]
    let switchMarginsMiniVertical: [Int32] = [
        switchMarginsMini[3], switchMarginsMini[0], switchMarginsMini[1], switchMarginsMini[2],
    ]
    if controlSize == .mini {
        return isVertical ? switchMarginsMiniVertical : switchMarginsMini
    }
    return isVertical ? switchMarginsNonMiniVertical : switchMarginsNonMini
}

func inflateRect(
    _ rect: WebCore.FloatRect,
    _ size: MacControlPixelSize,
    _ margins: [Int32],
    _ zoomLevel: Float
) -> WebCore.FloatRect {
    // Only do the inflation if the available width/height are too small. Otherwise try to
    // fit the glow/check space into the available box's width/height.
    // C++ float to int conversions: Int32(saturating:) (Scrollbar.swift).
    let widthDelta = Int32(
        saturating: rect.width() - (Float(size.width) + Float(margins[3]) * zoomLevel + Float(margins[1]) * zoomLevel)
    )
    let heightDelta = Int32(
        saturating: rect.height() - (Float(size.height) + Float(margins[0]) * zoomLevel + Float(margins[2]) * zoomLevel)
    )
    var result = rect
    if widthDelta < 0 {
        result.setX(result.x() - Float(margins[3]) * zoomLevel)
        result.setWidth(result.width() - Float(widthDelta))
    }
    if heightDelta < 0 {
        result.setY(result.y() - Float(margins[0]) * zoomLevel)
        result.setHeight(result.height() - Float(heightDelta))
    }
    return result
}

// Scales a table size by the zoom the way C++ does: int * float, truncated to int.
private func zoomedPixelSize(_ size: MacControlPixelSize, _ zoomFactor: Float) -> MacControlPixelSize {
    (Int32(saturating: Float(size.width) * zoomFactor), Int32(saturating: Float(size.height) * zoomFactor))
}

extension WebCore.RenderThemeMac {
    // C++ RenderThemeMac.mm radioSizes(), which pins both tables; supportsLargeFormControls() is constant.
    func radioSizes() -> [MacControlPixelSize] {
        if supportsLargeFormControls() {
            return [(14, 14), (12, 12), (10, 10), (16, 16)]
        }
        return [(16, 16), (12, 12), (10, 10), (0, 0)]
    }

    func controlSizeFromPixelSize(
        _ sizes: [MacControlPixelSize],
        _ minSize: MacControlPixelSize,
        _ zoomLevel: Float
    ) -> NSControl.ControlSize {
        // The C++ static_cast<int>(int * float): truncated, saturating, NaN to 0 (Int32(saturating:)).
        func fits(_ size: NSControl.ControlSize) -> Bool {
            let sized = sizes[size.tableIndex]
            return minSize.width >= Int32(saturating: Float(sized.width) * zoomLevel)
                && minSize.height >= Int32(saturating: Float(sized.height) * zoomLevel)
        }
        if supportsLargeFormControls() && fits(.large) {
            return .large
        }
        if fits(.regular) {
            return .regular
        }
        if fits(.small) {
            return .small
        }
        return .mini
    }

    func inflateControlPaintRect(
        _ appearance: WebCore.StyleAppearance,
        _ zoomedRect: inout WebCore.FloatRect,
        _ zoomFactor: Float,
        _ isVertical: Bool
    ) {
        // The C++'s BEGIN_BLOCK_OBJC_EXCEPTIONS has no Objective-C call in its body.
        let zoomRectSize: MacControlPixelSize = (
            Int32(saturating: zoomedRect.size().width()), Int32(saturating: zoomedRect.size().height())
        )
        switch appearance {
        case .Checkbox:
            let size = controlSizeFromPixelSize(checkboxSizes, zoomRectSize, zoomFactor)
            let zoomedSize = zoomedPixelSize(checkboxSizes[size.tableIndex], zoomFactor)
            zoomedRect = inflateRect(zoomedRect, zoomedSize, checkboxMargins(size), zoomFactor)
        case .Radio:
            let sizes = radioSizes()
            let size = controlSizeFromPixelSize(sizes, zoomRectSize, zoomFactor)
            let zoomedSize = zoomedPixelSize(sizes[size.tableIndex], zoomFactor)
            zoomedRect = inflateRect(zoomedRect, zoomedSize, radioMargins(size), zoomFactor)
        case .Switch:
            let logicalZoomRectSize = isVertical ? (zoomRectSize.height, zoomRectSize.width) : zoomRectSize
            let controlSize = controlSizeFromPixelSize(switchSizes, logicalZoomRectSize, zoomFactor)
            var zoomedSize = zoomedPixelSize(switchSizes[controlSize.tableIndex], zoomFactor)
            if isVertical {
                zoomedSize = (zoomedSize.height, zoomedSize.width)
            }
            zoomedRect = inflateRect(zoomedRect, zoomedSize, visualSwitchMargins(controlSize, isVertical), zoomFactor)
        case .PushButton, .DefaultButton, .Button:
            let largestControlSize: NSControl.ControlSize = supportsLargeFormControls() ? .large : .regular
            if zoomedRect.height() > Float(buttonSizes[largestControlSize.tableIndex].height) * zoomFactor {
                break
            }
            let size = controlSizeFromPixelSize(buttonSizes, zoomRectSize, zoomFactor)
            var zoomedSize = buttonSizes[size.tableIndex]
            zoomedSize.height = Int32(saturating: Float(zoomedSize.height) * zoomFactor)
            // Buttons don't ever constrain width, so the zoomed width can just be honored.
            zoomedSize.width = Int32(saturating: zoomedRect.width())
            zoomedRect = inflateRect(zoomedRect, zoomedSize, buttonMargins(size), zoomFactor)
        case .InnerSpinButton:
            let stepperMargin: [Int32] = [0, 0, 0, 0]
            let controlSize = controlSizeFromPixelSize(stepperSizes, zoomRectSize, zoomFactor)
            let zoomedSize = zoomedPixelSize(stepperSizes[controlSize.tableIndex], zoomFactor)
            zoomedRect = inflateRect(zoomedRect, zoomedSize, stepperMargin, zoomFactor)
        default:
            break
        }
    }

    // Copies of RenderThemeMac.mm's controlSizeForSystemFont and sizeForSystemFont, which its search field code still
    // calls, for minimumMenuListSize.
    func controlSizeForSystemFont(_ fontSize: Float) -> NSControl.ControlSize {
        if Double(fontSize) >= Double(NSFont.systemFontSize(for: .large)) && supportsLargeFormControls() {
            return .large
        }
        if Double(fontSize) >= Double(NSFont.systemFontSize(for: .regular)) {
            return .regular
        }
        if Double(fontSize) >= Double(NSFont.systemFontSize(for: .small)) {
            return .small
        }
        return .mini
    }

    func sizeForSystemFont(_ style: WebCore.LentConstComputedStyle, _ sizes: [MacControlPixelSize]) -> MacControlPixelSize {
        let result = sizes[controlSizeForSystemFont(style.usedFontSize()).tableIndex]
        if style.pointee.usedZoom() != 1 {
            return zoomedPixelSize(result, style.pointee.usedZoom())
        }
        return result
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func controlSupportsTints(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        let renderer = copy renderer
        #if ENABLE_FORM_CONTROL_REFRESH
        if renderer.settings().formControlRefreshEnabled() {
            // C++: RenderThemeMac.mm:1195 (RenderThemeCocoa::controlSupportsTints, a qualified call).
            return self.cocoaControlSupportsTints(renderer)
        }
        #endif
        // An alternate way to implement this would be to get the appropriate cell object
        // and call the private _needRedrawOnWindowChangedKeyState method. An advantage of
        // that would be that we would match AppKit behavior more closely, but a disadvantage
        // would be that we would rely on an AppKit SPI method.

        if !isEnabled(renderer) {
            return false
        }

        // Checkboxes only have tint when checked.
        if renderer[.Style].usedAppearance() == .Checkbox {
            return isChecked(renderer)
        }

        // For now assume other controls have tint if enabled.
        return true
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeMacInflateRectForControlRenderer(
    _ self: borrowing WebCore.RenderThemeMac,
    _ renderer: borrowing WebCore.RenderElement,
    _ rect: WebCore.FloatRect
) -> WebCore.FloatRect {
    let renderer = copy renderer
    var rect = rect
    #if ENABLE_FORM_CONTROL_REFRESH
    if renderer.settings().formControlRefreshEnabled() {
        // C++: RenderThemeMac.mm:1160, RenderThemeCocoa::inflateRectForControlRenderer (a qualified call), whose
        // refresh body is inflateRectForControlRendererForVectorBasedControls and whose base call is empty.
        return self.inflateRectForControlRendererForVectorBasedControls(renderer, rect) ?? rect
    }
    #endif

    let appearance = renderer[.Style].usedAppearance()

    switch appearance {
    case .Button, .Checkbox, .DefaultButton, .InnerSpinButton, .PushButton, .Radio, .Switch:
        self.inflateControlPaintRect(
            renderer[.Style].usedAppearance(),
            &rect,
            renderer[.Style].usedZoom(),
            !renderer.writingMode().isHorizontal()
        )
    case .Menulist:
        let zoomLevel = renderer[.Style].usedZoom()
        let controlSize = self.controlSizeFromPixelSize(
            popupButtonSizes,
            (Int32(saturating: rect.size().width()), Int32(saturating: rect.size().height())),
            zoomLevel
        )
        var size = popupButtonSizes[controlSize.tableIndex]
        size.height = Int32(saturating: Float(size.height) * zoomLevel)
        size.width = Int32(saturating: rect.width())
        rect = inflateRect(rect, size, popupButtonMargins(controlSize), zoomLevel)
    default:
        break
    }
    return rect
}

private let menuListSizes: [MacControlPixelSize] = [(9, 0), (5, 0), (0, 0), (13, 0)]

// C++ toTruncatedPaddingEdge(auto): std::trunc of an int or float.
private func toTruncatedPaddingEdge(_ value: Float) -> WebCore.Style.PaddingEdge {
    WebCore.Style.PaddingEdge.fixed(value.rounded(.towardZero))
}

extension WebCore.RenderThemeMac {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func meterSizeForBounds(
        _ renderMeter: borrowing WebCore.RenderMeter,
        _ bounds: WebCore.FloatRect
    ) -> WebCore.FloatSize {
        let renderMeter = copy renderMeter
        guard let control = renderMeter.ensureControlPartForRenderer() else {
            return bounds.size()
        }
        let controlStyle = extractControlStyleForRenderer(renderMeter)
        return control.sizeForBounds(bounds, controlStyle)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func supportsMeter(_ appearance: WebCore.StyleAppearance) -> Bool {
        appearance == .Meter
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func sliderTickSize() -> WebCore.IntSize {
        WebCore.IntSize(1, 3)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func sliderTickOffsetFromTrackCenter() -> Int32 {
        -9
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func controlPadding(
        _ appearance: WebCore.StyleAppearance,
        _ padding: WebCore.Style.PaddingBox,
        _ zoomFactor: Float
    ) -> WebCore.Style.PaddingBox {
        switch appearance {
        case .PushButton:
            // Just use 8px. AppKit wants to use 11px for mini buttons, but that padding is just too large
            // for real-world Web sites (creating a huge necessary minimum width for buttons whose space is
            // by definition constrained, since we select mini only for small cramped environments).
            // This also guarantees the HTML <button> will match our rendering by default, since we're using
            // a consistent padding.
            let edge = toTruncatedPaddingEdge(8 * zoomFactor)
            return WebCore.Style.PaddingBox(
                WebCore.Style.PaddingEdge.fixed(2),
                edge,
                WebCore.Style.PaddingEdge.fixed(3),
                edge
            )
        default:
            // C++: RenderThemeMac.mm:1706, RenderTheme::controlPadding (a qualified call).
            return super.controlPadding(appearance, padding, zoomFactor)
        }
    }
}

extension WebCore.RenderThemeMac {
    // C++: RenderThemeMac.mm:755, a virtual override (RenderThemeMac.h `final`).
    @cxx
    @implementation
    public override func controlRequiresPreWhiteSpace(_ appearance: WebCore.StyleAppearance) -> Bool {
        appearance == .PushButton
    }

    // C++: RenderThemeMac.mm:792, a virtual override (RenderThemeMac.h `final`).
    @cxx
    @implementation
    public override func attachmentIntrinsicSize(_ attachment: borrowing WebCore.RenderAttachment) -> WebCore.LayoutSize {
        WebCore.LayoutSize(WebCore.AttachmentLayout(attachment, .NonSelected).attachmentRect.size())
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeMacMinimumMenuListSize(
    _ self: borrowing WebCore.RenderThemeMac,
    _ style: WebCore.LentConstComputedStyle
) -> Int32 {
    self.sizeForSystemFont(style, menuListSizes).width
}

#endif
