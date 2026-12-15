/*
 * Copyright (C) 2016-2022 Apple Inc. All rights reserved.
 * Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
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

#pragma once

#include <WebCore/Icon.h>
#include <WebCore/RenderTheme.h>
#include <wtf/Platform.h>
#include <wtf/RetainPtr.h>

OBJC_CLASS NSDateComponentsFormatter;
struct AttachmentLayout;

#ifdef __OBJC__
#import <Foundation/NSObject.h>

@interface WebCoreRenderThemeBundle : NSObject
@end
#endif

namespace WebCore {

class LentComputedStyle;
class LentConstComputedStyle;
class Node;

#if ENABLE(FORM_CONTROL_REFRESH)

enum class CornerType : uint8_t {
    Noncontinuous,
    Continuous
};

struct RoundedShape {
    std::optional<Path> path;
    FloatRect boundingRect;
    float cornerRadius = 0;
    CornerType cornerType = CornerType::Noncontinuous;
};

struct PathWithSize {
    Path path;
    FloatSize originalSize;
};

enum class ShouldComputePath : bool  {
    No,
    Yes
};

enum class ControlSize : uint8_t {
    Micro,
    Mini,
    Small,
    Medium,
    Large,
    ExtraLarge
};

constexpr float controlTintLuminanceThreshold = 0.5f;

constexpr double kDisabledControlAlpha = 0.4;

constexpr float nativeControlBorderInlineSizeForVectorBasedControls = 1.0f;

constexpr auto cssValueForProgressAndMeterTrackColor = CSSValueID::AppleSystemOpaqueFill;

constexpr float defaultCornerRadiusForTextBasedControls = 5.f;

#if PLATFORM(MAC)
constexpr double trackThicknessForVectorBasedControls = 8.0;
#else
constexpr double trackThicknessForVectorBasedControls = 4.0;
#endif
constexpr double tickLengthForVectorBasedControls = trackThicknessForVectorBasedControls / 4.0;

#endif

class RenderThemeCocoa : public RenderTheme {
public:
    Color controlTintColor(const Style::ComputedStyle&, OptionSet<StyleColorOptions>) const;

    void adjustRepaintRect(const RenderBox&, FloatRect&) final;

    // FIXME: Move canShowCapsLockIndicatorForSwift() to Swift when WebKit's Swift can test HAVE(ACCELERATED_TEXT_INPUT).
    static bool canShowCapsLockIndicatorForSwift();

#if ENABLE(FORM_CONTROL_REFRESH)
    Color controlTintColorWithContrast(const Style::ComputedStyle&, OptionSet<StyleColorOptions>) const;
    static std::optional<RoundedShape> shapeForInteractionRegion(const RenderBox&, FloatRect, ShouldComputePath);
    static FloatSize inflateRectForInteractionRegion(const RenderElement&, FloatRect&);

    // FIXME: Move these helpers to Swift when the C++ painters that share them with RenderThemeCocoa.swift are in Swift.
    static void drawFocusRingForPathForVectorBasedControlsForSwift(const RenderElement&, NOESCAPE PaintInfoView, const FloatRect&, const Path&);
    static Color platformAdjustedColorForPressedStateForSwift(const Color&, OptionSet<StyleColorOptions>);
    static RoundedShape shapeForButtonForSwift(const RenderElement&, const FloatRect&);
    static RoundedShape shapeForCheckboxForSwift(const FloatRect&);
    static RoundedShape shapeForRadioButtonForSwift(const FloatRect&);
    static RoundedShape shapeForSearchFieldForSwift(const RenderElement&, const FloatRect&);
    static RoundedShape shapeForSliderThumbForSwift(const RenderElement&, const FloatRect&);
    static PathWithSize chevronDownBoldPathForSwift();
#if PLATFORM(MAC)
    static Color colorWithContrastOverlayForSwift(const Color&, OptionSet<StyleColorOptions>, float opacity);
    static FloatRect spinButtonRectForContentRectForSwift(const RenderElement&, const FloatRect&);
#endif
    bool controlSupportsTints(const RenderElement&) const override;
    bool supportsControlTints() const override { return true; }
#endif

    struct IconAndSize {
#if PLATFORM(IOS_FAMILY)
        RetainPtr<UIImage> icon;
#else
        RetainPtr<NSImage> icon;
#endif
        FloatSize size;
    };

#if ENABLE(VIDEO)
    Vector<String, 4> mediaControlsStyleSheets(const HTMLMediaElement&) final;
    String mediaControlsBase64StringForIconNameAndType(String, String) final;
    Vector<String, 2> mediaControlsScripts() final;
    RefPtr<FragmentedSharedBuffer> mediaControlsImageDataForIconNameAndType(String, String) final;
    String mediaControlsFormattedStringForDuration(double) final;
    String youTubeQuirkScript() final;
    String cnnQuirkScript() final;
#endif

#if ENABLE(FORM_CONTROL_REFRESH)
    Color submitButtonTextColor(const RenderText&) const final;
    float adjustedMaximumLogicalWidthForControl(const Style::ComputedStyle&, const Element&, float) const final;
#endif

    void purgeCaches() final;
    void adjustTextControlInnerTextStyle(Style::ComputedStyle&, const Style::ComputedStyle&, const Element*) const final;
    void adjustTextControlInnerPlaceholderStyle(Style::ComputedStyle&, const Style::ComputedStyle&, const Element*) const final;
    bool shouldHaveCapsLockIndicator(const HTMLInputElement&) const final;

#if ENABLE(CSS_TAP_HIGHLIGHT_COLOR)
    Color platformTapHighlightColor() const final { return SRGBA<uint8_t> { 26, 26, 26, 77 } ; }
#endif

protected:
    virtual Color pictureFrameColor(const RenderElement&);
#if ENABLE(ATTACHMENT_ELEMENT)
    int attachmentBaseline(const RenderAttachment&) const final;
    void paintAttachmentText(GraphicsContext&, AttachmentLayout*) final;
#endif

    void inflateRectForControlRenderer(const RenderElement&, FloatRect&) override;

    Style::LineWidthBox controlBorder(StyleAppearance, const FontCascade&, const Style::LineWidthBox& zoomedBox, float zoomFactor, const Element*) const override;

    Color platformSpellingMarkerColor(OptionSet<StyleColorOptions>) const final;
    Color platformDictationAlternativesMarkerColor(OptionSet<StyleColorOptions>) const final;
    Color platformGrammarMarkerColor(OptionSet<StyleColorOptions>) const final;

    void adjustCheckboxStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintCheckbox(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustRadioStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintRadio(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustButtonStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintButton(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustColorWellStyle(Style::ComputedStyle&, const Element*) const final;
    bool paintColorWell(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;
    void paintColorWellDecorations(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustColorWellSwatchStyle(Style::ComputedStyle&, const Element*) const final;
    void adjustColorWellSwatchOverlayStyle(Style::ComputedStyle&, const Element*) const final;
    void adjustColorWellSwatchWrapperStyle(Style::ComputedStyle&, const Element*) const final;
    bool paintColorWellSwatch(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustInnerSpinButtonStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintInnerSpinButton(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustTextFieldStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintTextField(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustTextAreaStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintTextArea(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustMenuListStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintMenuList(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustMenuListButtonStyle(Style::ComputedStyle&, const Element*) const override;
    void paintMenuListButtonDecorations(const RenderBox&, NOESCAPE PaintInfoView, FloatRect) override;
    bool paintMenuListButton(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustMeterStyle(Style::ComputedStyle&, const Element*) const final;
    bool paintMeter(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustListButtonStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintListButton(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustProgressBarStyle(Style::ComputedStyle&, const Element*) const final;
    bool paintProgressBar(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustSliderTrackStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintSliderTrack(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustSliderThumbSize(Style::ComputedStyle&, const Element*) const override;
    void adjustSliderThumbStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintSliderThumb(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustSearchFieldStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintSearchField(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustSearchFieldCancelButtonStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintSearchFieldCancelButton(const RenderBox&, NOESCAPE PaintInfoView, FloatRect) final;

    void adjustSearchFieldDecorationPartStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintSearchFieldDecorationPart(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustSearchFieldResultsDecorationPartStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintSearchFieldResultsDecorationPart(const RenderBox&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustSearchFieldResultsButtonStyle(Style::ComputedStyle&, const Element*) const override;
    bool paintSearchFieldResultsButton(const RenderBox&, NOESCAPE PaintInfoView, FloatRect) override;

    void adjustSwitchStyle(Style::ComputedStyle&, const Element*) const final;
    bool paintSwitch(const RenderElement&, NOESCAPE PaintInfoView, FloatRect) final;

    void paintPlatformResizer(const RenderLayerModelObject&, GraphicsContext&, const LayoutRect&) final;
    void paintPlatformResizerFrame(const RenderLayerModelObject&, GraphicsContext&, const LayoutRect&) final;

    bool supportsFocusRing(const RenderElement&, const Style::ComputedStyle&) const override;

#if ENABLE(FORM_CONTROL_REFRESH)
    // Safety: each NOESCAPE PaintInfoView below, and drawFocusRingForPathForVectorBasedControlsForSwift()'s, is lent
    // as RenderTheme.h's paint members say: for the call only, with nothing kept past it.
    bool adjustButtonStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustColorWellStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;
    bool paintColorWellForVectorBasedControls(const RenderElement&, NOESCAPE PaintInfoView, FloatRect);
    bool paintColorWellDecorationsForVectorBasedControls(const RenderElement&, NOESCAPE PaintInfoView, FloatRect);

    NODELETE bool adjustColorWellSwatchStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;
    NODELETE bool adjustColorWellSwatchOverlayStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;
    bool adjustColorWellSwatchWrapperStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustInnerSpinButtonStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;
    bool paintInnerSpinButtonForVectorBasedControls(const RenderElement&, NOESCAPE PaintInfoView, FloatRect);

    bool adjustTextFieldStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustTextAreaStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustMenuListStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustMenuListButtonStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;
    bool paintMenuListButtonDecorationsForVectorBasedControls(const RenderElement&, NOESCAPE PaintInfoView, FloatRect);

    NODELETE bool adjustMeterStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustListButtonStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    NODELETE bool adjustProgressBarStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;
    bool paintProgressBarForVectorBasedControls(const RenderElement&, NOESCAPE PaintInfoView, FloatRect);

    NODELETE bool adjustSliderTrackStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;
    bool paintSliderTrackForVectorBasedControls(const RenderElement&, NOESCAPE PaintInfoView, FloatRect);
    void paintSliderTicksForVectorBasedControls(const RenderElement&, PaintInfoView, FloatRect, bool isThumbVisible, Color tickColorOn, Color tickColorOff);

    bool adjustSearchFieldStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustSearchFieldCancelButtonStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustSearchFieldDecorationPartStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustSearchFieldResultsDecorationPartStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustSearchFieldResultsButtonStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool adjustSwitchStyleForVectorBasedControls(Style::ComputedStyle&, const Element*) const;

    bool paintPlatformResizerForVectorBasedControls(const RenderLayerModelObject&, GraphicsContext&, const LayoutRect&);
    NODELETE bool paintPlatformResizerFrameForVectorBasedControls(const RenderLayerModelObject&, GraphicsContext&, const LayoutRect&);

    NODELETE bool supportsFocusRingForVectorBasedControls(const RenderElement&, const Style::ComputedStyle&) const;

    bool adjustTextControlInnerPlaceholderStyleForVectorBasedControls(Style::ComputedStyle&, const Style::ComputedStyle&, const Element*) const;
    bool adjustTextControlInnerTextStyleForVectorBasedControls(Style::ComputedStyle&, const Style::ComputedStyle&, const Element*) const;

    Color buttonTextColor(OptionSet<StyleColorOptions>, bool) const;

    bool mayNeedBleedAvoidance(const Style::ComputedStyle&) const final;
#endif

    bool isSubmitStyleButton(const Node*) const;

private:
    void paintFileUploadIconDecorations(const RenderElement& inputRenderer, const RenderElement& buttonRenderer, const PaintInfo&, const FloatRect&, Icon*, FileUploadDecorations) final;

    Seconds animationRepeatIntervalForProgressBar(const RenderProgress&) const final;

#if ENABLE(APPLE_PAY)
    void adjustApplePayButtonStyle(Style::ComputedStyle&, const Element*) const final;
#endif

    LayoutRect adjustedPaintRect(const RenderBox&, LayoutRect) const final;

#if ENABLE(VIDEO)
    String m_mediaControlsLocalizedStringsScript;
    String m_mediaControlsScript;
    String m_mediaControlsStyleSheet;
    const RetainPtr<NSDateComponentsFormatter> m_durationFormatter;
    String m_youTubeCaptionQuirkScript;
    String m_cnnCaptionQuirkScript;
#endif // ENABLE(VIDEO)
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_PRIVATE_FILEID("WebCore/RenderThemeCocoa.swift");

}

// Defined in RenderThemeCocoa.swift: overrides that take a C++ reference to a value. Swift cannot implement such a
// member without @unsafe, since C++ callers may change the value through another reference during the call.
bool renderThemeCocoaMayNeedBleedAvoidance(const WebCore::RenderThemeCocoa& self, WebCore::LentConstComputedStyle);
WebCore::FloatRect renderThemeCocoaAdjustRepaintRect(WebCore::RenderThemeCocoa& self, const WebCore::RenderBox& renderer, WebCore::FloatRect);
void renderThemeCocoaAdjustSliderThumbSize(const WebCore::RenderThemeCocoa& self, WebCore::LentComputedStyle, const WebCore::Element*);
void renderThemeCocoaAdjustSliderThumbStyle(const WebCore::RenderThemeCocoa& self, WebCore::LentComputedStyle, const WebCore::Element*);
WebCore::FloatRect renderThemeCocoaInflateRectForControlRenderer(WebCore::RenderThemeCocoa& self, const WebCore::RenderElement& renderer, WebCore::FloatRect);
