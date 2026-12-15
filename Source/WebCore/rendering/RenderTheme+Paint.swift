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

internal import WebCore_Private.Core.ApplePayButtonPart
internal import WebCore_Private.Core.ButtonPart
internal import WebCore_Private.Core.ColorWellPart
internal import WebCore_Private.Core.ControlPart
internal import WebCore_Private.Core.ControlStyle
internal import WebCore_Private.Core.Document
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatRoundedRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.GraphicsContext
internal import WebCore_Private.Core.ImageControlsButtonPart
internal import WebCore_Private.Core.InnerSpinButtonPart
internal import WebCore_Private.Core.IntRect
internal import WebCore_Private.Core.LayoutRect
internal import WebCore_Private.Core.MenuListButtonPart
internal import WebCore_Private.Core.MenuListPart
internal import WebCore_Private.Core.MeterPart
internal import WebCore_Private.Core.PaintInfo
internal import WebCore_Private.Core.ProgressBarPart
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderElement
internal import WebCore_Private.Core.RenderMeter
internal import WebCore_Private.Core.RenderObject
internal import WebCore_Private.Core.RenderTheme
internal import WebCore_Private.Core.SearchFieldCancelButtonPart
internal import WebCore_Private.Core.SearchFieldPart
internal import WebCore_Private.Core.SearchFieldResultsPart
internal import WebCore_Private.Core.Settings
internal import WebCore_Private.Core.SliderThumbPart
internal import WebCore_Private.Core.SliderTrackPart
internal import WebCore_Private.Core.StyleAppearance
internal import WebCore_Private.Core.SwitchPart
internal import WebCore_Private.Core.TextAreaPart
internal import WebCore_Private.Core.TextFieldPart
internal import WebCore_Private.Core.ToggleButtonPart

extension WebCore.RenderTheme {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func createControlPart(_ renderer: borrowing WebCore.RenderElement) -> FormControlsControlPartPtr {
        let appearance = renderer[.Style].usedAppearance()

        switch appearance {
        case .None, .Auto, .Base, .BaseSelect:
            break
        case .Checkbox, .Radio:
            return WebCore.formControlsMakeToggleButtonPart(appearance)
        case .PushButton, .SquareButton, .Button, .DefaultButton:
            return WebCore.formControlsMakeButtonPart(appearance)
        case .Menulist:
            return WebCore.formControlsMakeMenuListPart()
        case .MenulistButton:
            return WebCore.formControlsMakeMenuListButtonPart()
        case .Meter:
            return WebCore.formControlsMakeMeterPart()
        case .ProgressBar:
            return WebCore.formControlsMakeProgressBarPart()
        case .SliderHorizontal, .SliderVertical:
            return WebCore.formControlsMakeSliderTrackPart(appearance)
        case .SearchField:
            return WebCore.formControlsMakeSearchFieldPart()
        #if ENABLE_APPLE_PAY
        case .ApplePayButton:
            return WebCore.formControlsMakeApplePayButtonPart()
        #endif
        #if ENABLE_ATTACHMENT_ELEMENT
        case .Attachment, .BorderlessAttachment:
            break
        #endif
        case .Listbox, .TextArea:
            return WebCore.formControlsMakeTextAreaPart(appearance)
        case .TextField:
            return WebCore.formControlsMakeTextFieldPart()
        case .ColorWellSwatch, .ColorWellSwatchOverlay, .ColorWellSwatchWrapper:
            break
        case .ColorWell:
            return WebCore.formControlsMakeColorWellPart()
        #if ENABLE_SERVICE_CONTROLS
        case .ImageControlsButton:
            return WebCore.formControlsMakeImageControlsButtonPart()
        #endif
        case .InnerSpinButton:
            return WebCore.formControlsMakeInnerSpinButtonPart()
        case .ListButton, .SearchFieldDecoration:
            break
        case .SearchFieldResultsDecoration, .SearchFieldResultsButton:
            return WebCore.formControlsMakeSearchFieldResultsPart(appearance)
        case .SearchFieldCancelButton:
            return WebCore.formControlsMakeSearchFieldCancelButtonPart()
        case .SliderThumbHorizontal, .SliderThumbVertical:
            return WebCore.formControlsMakeSliderThumbPart(appearance)
        case .Switch:
            return WebCore.formControlsMakeSwitchPart()
        @unknown default:
            break
        }

        assertionFailure()
        return FormControlsControlPartPtr()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func paint(
        _ box: borrowing WebCore.RenderBox,
        _ part: WebCore.ControlPart,
        _ paintInfo: WebCore.PaintInfoView,
        _ rect: WebCore.LayoutRect
    ) -> Bool {
        let box = copy box
        guard !repaintForTintsOrSkipsPainting(box, paintInfo) else {
            return false
        }

        updateControlPartForRenderer(part, box)

        let deviceScaleFactor = box.document().deviceScaleFactor()
        let zoomedRect = WebCore.snapRectToDevicePixels(rect, deviceScaleFactor)
        let borderRect = WebCore.formControlsControlPartBorderRect(box, zoomedRect, deviceScaleFactor)
        let controlStyle = extractControlStyleForRenderer(box)

        paintInfo.lentContext().drawControlPart(part, borderRect, deviceScaleFactor, controlStyle)
        return false
    }

    // If painting is disabled, but we aren't updating control tints, then just bail.
    // If we are updating control tints, just schedule a repaint if the theme supports tinting
    // for that control.
    private func repaintForTintsOrSkipsPainting(_ box: WebCore.RenderBox, _ paintInfo: WebCore.PaintInfoView) -> Bool {
        if paintInfo.lentContext().invalidatingControlTints() {
            if controlSupportsTints(box) {
                box.repaint()
            }
            return true
        }
        return paintInfo.paintingDisabled()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func paint(_ box: borrowing WebCore.RenderBox, _ paintInfo: WebCore.PaintInfoView, _ rect: WebCore.LayoutRect) -> Bool {
        let box = copy box
        guard !repaintForTintsOrSkipsPainting(box, paintInfo) else {
            return false
        }

        let appearance = box[.Style].usedAppearance()

        guard canPaint(paintInfo, box.settings(), appearance) else {
            return false
        }

        let deviceScaleFactor = box.document().deviceScaleFactor()
        let devicePixelSnappedRect = WebCore.snapRectToDevicePixels(rect, deviceScaleFactor)

        switch appearance {
        case .Checkbox:
            return paintCheckbox(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:918
        case .Radio:
            return paintRadio(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:920
        case .ColorWell:
            return paintColorWell(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:922
        case .ColorWellSwatch:
            return paintColorWellSwatch(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:924
        case .PushButton, .SquareButton, .DefaultButton, .Button:
            return paintButton(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:929
        case .Menulist:
            return paintMenuList(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:931
        case .MenulistButton:
            return paintMenuListButton(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:933
        case .Meter:
            return paintMeter(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:935
        case .ProgressBar:
            return paintProgressBar(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:937
        case .SliderHorizontal, .SliderVertical:
            return paintSliderTrack(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:940
        case .SliderThumbHorizontal, .SliderThumbVertical:
            return paintSliderThumb(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:943
        case .TextField:
            return paintTextField(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:945
        case .TextArea:
            return paintTextArea(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:947
        case .Listbox:
            return true
        case .InnerSpinButton:
            return paintInnerSpinButton(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:951
        case .SearchField:
            return paintSearchField(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:953
        case .SearchFieldCancelButton:
            return paintSearchFieldCancelButton(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:955
        case .SearchFieldDecoration:
            return paintSearchFieldDecorationPart(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:957
        case .SearchFieldResultsDecoration:
            return paintSearchFieldResultsDecorationPart(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:959
        case .SearchFieldResultsButton:
            return paintSearchFieldResultsButton(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:961
        case .Switch:
            return paintSwitch(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:963
        #if ENABLE_SERVICE_CONTROLS
        case .ImageControlsButton:
            return paintImageControlsButton(box, paintInfo, WebCore.snappedIntRect(rect))
        #endif
        case .ListButton:
            return paintListButton(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:969
        #if ENABLE_ATTACHMENT_ELEMENT
        case .Attachment, .BorderlessAttachment:
            return paintAttachment(box, paintInfo, WebCore.snappedIntRect(rect)) // C++: RenderTheme.cpp:973
        #endif
        default:
            return true // We don't support the appearance, so let the normal background/border paint.
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func paintBorderOnly(_ box: borrowing WebCore.RenderBox, _ paintInfo: WebCore.PaintInfoView) -> Bool {
        guard !paintInfo.paintingDisabled() else {
            return false
        }

        #if WTF_PLATFORM_IOS_FAMILY
        let appearance = box[.Style].usedAppearance()
        return appearance != .None && appearance != .Base
        #else
        // Call the appropriate paint method based off the appearance value.
        switch box[.Style].usedAppearance() {
        case .TextField, .Listbox, .TextArea, .MenulistButton, .SearchField:
            return true
        default:
            return false
        }
        #endif
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func paintDecorations(_ box: borrowing WebCore.RenderBox, _ paintInfo: WebCore.PaintInfoView, _ rect: WebCore.LayoutRect) {
        let box = copy box
        guard !paintInfo.paintingDisabled() else {
            return
        }

        let devicePixelSnappedRect = WebCore.snapRectToDevicePixels(rect, box.document().deviceScaleFactor())

        // Call the appropriate paint method based off the appearance value.
        switch box[.Style].usedAppearance() {
        case .MenulistButton:
            paintMenuListButtonDecorations(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:1037
        case .TextField:
            paintTextFieldDecorations(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:1040
        case .TextArea:
            paintTextAreaDecorations(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:1043
        case .ColorWell:
            paintColorWellDecorations(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:1046
        case .Menulist:
            paintMenuListDecorations(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:1049
        case .SliderThumbHorizontal, .SearchField:
            paintSearchFieldDecorations(box, paintInfo, devicePixelSnappedRect) // C++: RenderTheme.cpp:1053
        default:
            break
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func meterSizeForBounds(_: borrowing WebCore.RenderMeter, _ bounds: WebCore.FloatRect) -> WebCore.FloatSize {
        bounds.size()
    }
}
