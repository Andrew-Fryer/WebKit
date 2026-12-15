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

#import "config.h"

#if PLATFORM(MAC)

#import "Helpers/Test.h"
#import <WebCore/Color.h>
#import <WebCore/ControlStyle.h>
#import <WebCore/GeometryUtilities.h>
#import <WebCore/GraphicsContext.h>
#import <WebCore/ImageBuffer.h>
#import <WebCore/Path.h>
#import <WebCore/PixelBuffer.h>
#import <WebCore/SliderTrackPart.h>
#import <WebCore/StyleAppearance.h>
#import <WebCore/Theme.h>
#import <WebCore/ThemeTypes.h>
#import <wtf/StdLibExtras.h>
#import <wtf/text/TextStream.h>

#if ENABLE(APPLE_PAY)
#import <WebCore/ApplePayLogoSystemImage.h>
#endif

namespace TestWebKitAPI {

template<typename T>
static std::string streamed(T value)
{
    WTF::TextStream stream;
    stream << value;
    return makeUTF8CString(stream.release()).toStdString();
}

TEST(FormControlsTests, StyleAppearanceNames)
{
    using enum WebCore::StyleAppearance;
    EXPECT_EQ(streamed(None), "none");
    EXPECT_EQ(streamed(Auto), "auto");
    EXPECT_EQ(streamed(Base), "base");
    EXPECT_EQ(streamed(BaseSelect), "base-select");
    EXPECT_EQ(streamed(Checkbox), "checkbox");
    EXPECT_EQ(streamed(Radio), "radio");
    EXPECT_EQ(streamed(PushButton), "push-button");
    EXPECT_EQ(streamed(SquareButton), "square-button");
    EXPECT_EQ(streamed(Button), "button");
    EXPECT_EQ(streamed(DefaultButton), "default-button");
    EXPECT_EQ(streamed(Listbox), "listbox");
    EXPECT_EQ(streamed(Menulist), "menulist");
    EXPECT_EQ(streamed(MenulistButton), "menulist-button");
    EXPECT_EQ(streamed(Meter), "meter");
    EXPECT_EQ(streamed(ProgressBar), "progress-bar");
    EXPECT_EQ(streamed(SliderHorizontal), "slider-horizontal");
    EXPECT_EQ(streamed(SliderVertical), "slider-vertical");
    EXPECT_EQ(streamed(SearchField), "searchfield");
#if ENABLE(APPLE_PAY)
    EXPECT_EQ(streamed(ApplePayButton), "apple-pay-button");
#endif
#if ENABLE(ATTACHMENT_ELEMENT)
    EXPECT_EQ(streamed(Attachment), "attachment");
    EXPECT_EQ(streamed(BorderlessAttachment), "borderless-attachment");
#endif
    EXPECT_EQ(streamed(TextArea), "textarea");
    EXPECT_EQ(streamed(TextField), "textfield");
    EXPECT_EQ(streamed(ColorWell), "color-well");
    EXPECT_EQ(streamed(ColorWellSwatch), "color-well-swatch");
    EXPECT_EQ(streamed(ColorWellSwatchOverlay), "color-well-swatch-overlay");
    EXPECT_EQ(streamed(ColorWellSwatchWrapper), "color-well-swatch-wrapper");
#if ENABLE(SERVICE_CONTROLS)
    EXPECT_EQ(streamed(ImageControlsButton), "image-controls-button");
#endif
    EXPECT_EQ(streamed(InnerSpinButton), "inner-spin-button");
    EXPECT_EQ(streamed(ListButton), "list-button");
    EXPECT_EQ(streamed(SearchFieldDecoration), "searchfield-decoration");
    EXPECT_EQ(streamed(SearchFieldResultsDecoration), "searchfield-results-decoration");
    EXPECT_EQ(streamed(SearchFieldResultsButton), "searchfield-results-button");
    EXPECT_EQ(streamed(SearchFieldCancelButton), "searchfield-cancel-button");
    EXPECT_EQ(streamed(SliderThumbHorizontal), "sliderthumb-horizontal");
    EXPECT_EQ(streamed(SliderThumbVertical), "sliderthumb-vertical");
    EXPECT_EQ(streamed(Switch), "switch");
}

TEST(FormControlsTests, ThemeFontNames)
{
    using enum WebCore::ThemeFont;
    EXPECT_EQ(streamed(CaptionFont), "caption-font");
    EXPECT_EQ(streamed(IconFont), "icon-font");
    EXPECT_EQ(streamed(MenuFont), "menu-font");
    EXPECT_EQ(streamed(MessageBoxFont), "messagebox-font");
    EXPECT_EQ(streamed(SmallCaptionFont), "small-caption-font");
    EXPECT_EQ(streamed(StatusBarFont), "statusbar-font");
    EXPECT_EQ(streamed(MiniControlFont), "minicontrol-font");
    EXPECT_EQ(streamed(SmallControlFont), "small-control-font");
    EXPECT_EQ(streamed(ControlFont), "control-font");
}

TEST(FormControlsTests, ThemeColorNames)
{
    using enum WebCore::ThemeColor;
    EXPECT_EQ(streamed(ActiveBorderColor), "active-border-color");
    EXPECT_EQ(streamed(ActiveCaptionColor), "active-caption-color");
    EXPECT_EQ(streamed(ActiveTextColor), "active-text-color");
    EXPECT_EQ(streamed(AppWorkspaceColor), "app-workspace-color");
    EXPECT_EQ(streamed(BackgroundColor), "background-color");
    EXPECT_EQ(streamed(ButtonFaceColor), "button-face-color");
    EXPECT_EQ(streamed(ButtonHighlightColor), "button-highlight-color");
    EXPECT_EQ(streamed(ButtonShadowColor), "button-shadow-color");
    EXPECT_EQ(streamed(ButtonTextColor), "button-text-color");
    EXPECT_EQ(streamed(CanvasColor), "canvas-color");
    EXPECT_EQ(streamed(CanvasTextColor), "canvas-text-color");
    EXPECT_EQ(streamed(CaptionTextColor), "caption-text-color");
    EXPECT_EQ(streamed(FieldColor), "field-color");
    EXPECT_EQ(streamed(FieldTextColor), "field-text-color");
    EXPECT_EQ(streamed(GrayTextColor), "gray-text-color");
    EXPECT_EQ(streamed(HighlightColor), "highlight-color");
    EXPECT_EQ(streamed(HighlightTextColor), "highlight-text-color");
    EXPECT_EQ(streamed(InactiveBorderColor), "inactive-border-color");
    EXPECT_EQ(streamed(InactiveCaptionColor), "inactive-caption-color");
    EXPECT_EQ(streamed(InactiveCaptionTextColor), "inactive-caption-text-color");
    EXPECT_EQ(streamed(InfoBackgroundColor), "info-background-color");
    EXPECT_EQ(streamed(InfoTextColor), "info-text-color");
    EXPECT_EQ(streamed(LinkTextColor), "link-text-color");
    EXPECT_EQ(streamed(MatchColor), "match-color");
    EXPECT_EQ(streamed(MenuTextColor), "menu-text-color");
    EXPECT_EQ(streamed(ScrollbarColor), "scrollbar-color");
    EXPECT_EQ(streamed(ThreeDDarkShadowColor), "threeD-dark-shadow-color");
    EXPECT_EQ(streamed(ThreeDFaceColor), "threeD-face-color");
    EXPECT_EQ(streamed(ThreeDHighlightColor), "threeD-highlight-color");
    EXPECT_EQ(streamed(ThreeDLightShadowColor), "threeD-light-shadow-color");
    EXPECT_EQ(streamed(ThreeDShadowColor), "threeD-shadow-color");
    EXPECT_EQ(streamed(VisitedTextColor), "visited-text-color");
    EXPECT_EQ(streamed(WindowColor), "window-color");
    EXPECT_EQ(streamed(WindowFrameColor), "window-frame-color");
    EXPECT_EQ(streamed(WindowTextColor), "window-text-color");
    EXPECT_EQ(streamed(FocusRingColor), "focus-ring-color");
}

TEST(FormControlsTests, ControlStyleStateNames)
{
    using enum WebCore::ControlStyle::State;
    EXPECT_EQ(streamed(Hovered), "hovered");
    EXPECT_EQ(streamed(Pressed), "pressed");
    EXPECT_EQ(streamed(Focused), "focused");
    EXPECT_EQ(streamed(Enabled), "enabled");
    EXPECT_EQ(streamed(Checked), "checked");
    EXPECT_EQ(streamed(Default), "default");
    EXPECT_EQ(streamed(WindowActive), "window-active");
    EXPECT_EQ(streamed(Indeterminate), "indeterminate");
    EXPECT_EQ(streamed(SpinUp), "spin-up");
    EXPECT_EQ(streamed(Presenting), "presenting");
    EXPECT_EQ(streamed(FormSemanticContext), "form-semantic-context");
    EXPECT_EQ(streamed(DarkAppearance), "dark-appearance");
    EXPECT_EQ(streamed(InlineFlippedWritingMode), "inline-flipped-writing-mode");
    EXPECT_EQ(streamed(LargeControls), "large-controls");
    EXPECT_EQ(streamed(ReadOnly), "read-only");
    EXPECT_EQ(streamed(ListButton), "list-button");
    EXPECT_EQ(streamed(ListButtonPressed), "list-button-pressed");
    EXPECT_EQ(streamed(VerticalWritingMode), "vertical-writing-mode");
}

// The pixels of a fresh buffer of the size, after the drawing.
template<typename Draw>
static RefPtr<WebCore::PixelBuffer> drawnPixels(WebCore::IntSize size, Draw&& draw)
{
    RefPtr buffer = WebCore::ImageBuffer::create(size, WebCore::RenderingMode::Unaccelerated, WebCore::RenderingPurpose::Unspecified, 1, WebCore::ColorSpace::SRGB(), WebCore::PixelFormat::BGRA8);
    if (!buffer)
        return nullptr;
    draw(buffer->context());
    return buffer->getPixelBuffer({ WebCore::AlphaPremultiplication::Premultiplied, WebCore::PixelFormat::RGBA8, WebCore::ColorSpace::SRGB() }, { { }, size });
}

static bool samePixels(RefPtr<WebCore::PixelBuffer> a, RefPtr<WebCore::PixelBuffer> b)
{
    return a && b && equalSpans(a->bytes(), b->bytes());
}

static RefPtr<WebCore::PixelBuffer> blankPixels(WebCore::IntSize size)
{
    return drawnPixels(size, [](WebCore::GraphicsContext&) { });
}

static RefPtr<WebCore::PixelBuffer> namedImagePixels(const String& name, WebCore::IntSize size)
{
    return drawnPixels(size, [&](WebCore::GraphicsContext& context) {
        WebCore::Theme::singleton().drawNamedImage(name, context, size);
    });
}

// The wireless playback icon, filled black: the largest rect of its aspect ratio inside the size, centered.
static void drawWirelessPlaybackIcon(WebCore::GraphicsContext& context, WebCore::FloatSize size)
{
    WebCore::GraphicsContextStateSaver stateSaver(context);
    context.setFillColor(WebCore::Color::black);

    WebCore::FloatSize iconSize { 32, 24.016 };
    auto iconRect = WebCore::largestRectWithAspectRatioInsideRect(iconSize.aspectRatio(), { { }, size });
    context.translate(iconRect.x(), iconRect.y());
    context.scale(iconRect.width() / iconSize.width());

    WebCore::Path outline;
    outline.moveTo({ 24.066, 18 });
    outline.addLineTo({ 22.111, 16 });
    outline.addLineTo({ 30, 16 });
    outline.addLineTo({ 30, 2 });
    outline.addLineTo({ 2, 2 });
    outline.addLineTo({ 2, 16 });
    outline.addLineTo({ 9.908, 16 });
    outline.addLineTo({ 7.953, 18 });
    outline.addLineTo({ 0, 18 });
    outline.addLineTo({ 0, 0 });
    outline.addLineTo({ 32, 0 });
    outline.addLineTo({ 32, 18 });
    outline.addLineTo({ 24.066, 18 });
    outline.closeSubpath();
    outline.moveTo({ 26.917, 24.016 });
    outline.addLineTo({ 5.040, 24.016 });
    outline.addLineTo({ 15.978, 12.828 });
    outline.addLineTo({ 26.917, 24.016 });
    outline.closeSubpath();
    context.fillPath(outline);
}

TEST(FormControlsTests, WirelessPlaybackNamedImage)
{
    // One size of the icon's aspect ratio and two that center it across and down.
    for (WebCore::IntSize size : { WebCore::IntSize { 64, 48 }, WebCore::IntSize { 96, 48 }, WebCore::IntSize { 48, 64 } }) {
        auto expected = drawnPixels(size, [&](WebCore::GraphicsContext& context) {
            drawWirelessPlaybackIcon(context, size);
        });
        auto drawn = namedImagePixels("wireless-playback"_s, size);
        EXPECT_FALSE(samePixels(expected, blankPixels(size)));
        EXPECT_TRUE(samePixels(drawn, expected)) << size.width() << "x" << size.height();
    }
}

TEST(FormControlsTests, UnknownNamedImageDrawsNothing)
{
    WebCore::IntSize size { 64, 48 };
    for (auto name : { "unknown"_s, "Wireless-Playback"_s, ""_s })
        EXPECT_TRUE(samePixels(namedImagePixels(name, size), blankPixels(size))) << name;
}

TEST(FormControlsTests, InvertedNamedImage)
{
    auto& theme = WebCore::Theme::singleton();
#if ENABLE(APPLE_PAY)
    EXPECT_EQ(theme.invertedNamedImage("apple-pay-logo-black"_s), "apple-pay-logo-white"_s);
    EXPECT_EQ(theme.invertedNamedImage("apple-pay-logo-white"_s), "apple-pay-logo-black"_s);
#endif
    EXPECT_EQ(theme.invertedNamedImage("wireless-playback"_s), "wireless-playback"_s);
    EXPECT_EQ(theme.invertedNamedImage("unknown"_s), "unknown"_s);
}

#if ENABLE(APPLE_PAY)

TEST(FormControlsTests, ApplePayLogoNamedImages)
{
    WebCore::IntSize size { 80, 40 };
    auto logoPixels = [&](WebCore::ApplePayLogoStyle style) {
        return drawnPixels(size, [&](WebCore::GraphicsContext& context) {
            context.drawSystemImage(WebCore::ApplePayLogoSystemImage::create(style), { { }, size });
        });
    };
    auto black = logoPixels(WebCore::ApplePayLogoStyle::Black);
    auto white = logoPixels(WebCore::ApplePayLogoStyle::White);
    EXPECT_TRUE(samePixels(namedImagePixels("apple-pay-logo-black"_s, size), black));
    EXPECT_TRUE(samePixels(namedImagePixels("apple-pay-logo-white"_s, size), white));
    // Where the system draws the two logos, they differ, so each name draws its own.
    if (!samePixels(black, white)) {
        EXPECT_FALSE(samePixels(namedImagePixels("apple-pay-logo-black"_s, size), white));
        EXPECT_FALSE(samePixels(namedImagePixels("apple-pay-logo-white"_s, size), black));
    }
}

#endif // ENABLE(APPLE_PAY)

struct TickCase {
    WebCore::StyleAppearance appearance;
    WebCore::FloatRect rect;
    WebCore::IntRect trackBounds;
    WebCore::IntSize thumbSize;
    Vector<double> tickRatios;
    float zoomFactor;
    OptionSet<WebCore::ControlStyle::State> states;
    // The ticks expected, each a rect filled with the style's text color.
    Vector<WebCore::FloatRect> ticks;
};

static void checkTicks(const TickCase& tickCase)
{
    WebCore::IntSize size { 160, 160 };
    auto tickRatios = tickCase.tickRatios;
    auto part = WebCore::SliderTrackPart::create(tickCase.appearance, tickCase.thumbSize, tickCase.trackBounds, WTF::move(tickRatios), 0.5);
    WebCore::ControlStyle style;
    style.states = tickCase.states;
    style.zoomFactor = tickCase.zoomFactor;
    style.textColor = WebCore::Color::black;

    auto drawn = drawnPixels(size, [&](WebCore::GraphicsContext& context) {
        part->drawTicks(context, tickCase.rect, style);
    });
    auto expected = drawnPixels(size, [&](WebCore::GraphicsContext& context) {
        context.setFillColor(WebCore::Color::black);
        for (auto& tick : tickCase.ticks)
            context.fillRect(tick);
    });
    EXPECT_TRUE(samePixels(drawn, expected));
}

TEST(FormControlsTests, SliderWithoutTicksDrawsNothing)
{
    checkTicks({ WebCore::StyleAppearance::SliderHorizontal, { 8, 4, 120, 40 }, { 4, 0, 112, 40 }, { 21, 21 }, { }, 1, { }, { } });
    checkTicks({ WebCore::StyleAppearance::SliderVertical, { 4, 8, 40, 120 }, { 0, 4, 40, 112 }, { 21, 21 }, { }, 1, { }, { } });
}

// The tick region starts half a thumb in from the track's start, moved by the rect's origin, and is the track's length
// less the thumb's; each tick is at the rounded position of its ratio in it, 9 px (zoomed) before the rect's center
// across the track.
TEST(FormControlsTests, HorizontalSliderTicks)
{
    using enum WebCore::ControlStyle::State;
    checkTicks({ WebCore::StyleAppearance::SliderHorizontal, { 8, 4, 120, 40 }, { 4, 0, 112, 40 }, { 21, 21 }, { 0, 0.25, 0.6, 1 }, 1, { },
        { { 22, 15, 1, 3 }, { 45, 15, 1, 3 }, { 77, 15, 1, 3 }, { 113, 15, 1, 3 } } });
    // A vertical writing mode alone does not flip a horizontal slider.
    checkTicks({ WebCore::StyleAppearance::SliderHorizontal, { 8, 4, 120, 40 }, { 4, 0, 112, 40 }, { 21, 21 }, { 0, 0.25, 0.6, 1 }, 1, { VerticalWritingMode },
        { { 22, 15, 1, 3 }, { 45, 15, 1, 3 }, { 77, 15, 1, 3 }, { 113, 15, 1, 3 } } });
    checkTicks({ WebCore::StyleAppearance::SliderHorizontal, { 0, 0, 120, 40 }, { 0, 0, 120, 40 }, { 22, 22 }, { 0, 0.5, 1 }, 2, { },
        { { 10, 2, 2, 6 }, { 59, 2, 2, 6 }, { 108, 2, 2, 6 } } });
}

TEST(FormControlsTests, HorizontalSliderTicksInlineFlipped)
{
    using enum WebCore::ControlStyle::State;
    checkTicks({ WebCore::StyleAppearance::SliderHorizontal, { 8, 4, 120, 40 }, { 4, 0, 112, 40 }, { 21, 21 }, { 0, 0.25, 0.6, 1 }, 1, { InlineFlippedWritingMode },
        { { 113, 15, 1, 3 }, { 90, 15, 1, 3 }, { 58, 15, 1, 3 }, { 22, 15, 1, 3 } } });
}

// A vertical slider in a horizontal writing mode runs bottom to top, so its ticks are flipped; in a vertical writing
// mode they run top to bottom unless the inline direction is flipped as well.
TEST(FormControlsTests, VerticalSliderTicks)
{
    using enum WebCore::ControlStyle::State;
    checkTicks({ WebCore::StyleAppearance::SliderVertical, { 4, 8, 40, 120 }, { 0, 4, 40, 112 }, { 21, 21 }, { 0, 0.25, 0.6, 1 }, 1, { },
        { { 15, 113, 3, 1 }, { 15, 90, 3, 1 }, { 15, 58, 3, 1 }, { 15, 22, 3, 1 } } });
    checkTicks({ WebCore::StyleAppearance::SliderVertical, { 4, 8, 40, 120 }, { 0, 4, 40, 112 }, { 21, 21 }, { 0, 0.25, 0.6, 1 }, 1, { VerticalWritingMode },
        { { 15, 22, 3, 1 }, { 15, 45, 3, 1 }, { 15, 77, 3, 1 }, { 15, 113, 3, 1 } } });
    checkTicks({ WebCore::StyleAppearance::SliderVertical, { 4, 8, 40, 120 }, { 0, 4, 40, 112 }, { 21, 21 }, { 0, 0.25, 0.6, 1 }, 1, { VerticalWritingMode, InlineFlippedWritingMode },
        { { 15, 113, 3, 1 }, { 15, 90, 3, 1 }, { 15, 58, 3, 1 }, { 15, 22, 3, 1 } } });
}

} // namespace TestWebKitAPI

#endif // PLATFORM(MAC)
