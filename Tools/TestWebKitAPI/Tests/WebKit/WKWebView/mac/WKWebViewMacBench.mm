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
#import "WKWebViewMacBenchInputs.h"
#import <cstdio>
#import <cstdlib>
#import <wtf/StdLibExtras.h>
#import <wtf/text/CString.h>
#import <wtf/text/WTFString.h>

// The Mac view layer's speed, one shape per TEST, through WKWebView's production entry points (a real web view in a
// window, scripted: WKWebViewMacBenchInputs.h). Without WEBKIT_RUN_BENCHMARKS each test runs one pass and EXPECT_EQs
// its checksum against the recorded value. With WEBKIT_RUN_BENCHMARKS=1 it runs a fixed number of passes per shape
// (timedPasses*, about two seconds of work each), so the work depends on the view's speed and not on a wall-clock
// cutoff, and prints
//     <Shape>: <ms> ms <rate> MB/s checksum=<hex>
// where <ms> is the time spent inside the calls under test and <rate>, labeled "MB/s", is such calls per millisecond.
// For the shapes that send an event, the calls are the responder methods, which return before the web process
// replies. For TextInputQueries, SelectionChange and ValidateUserInterfaceItemSweep the time includes the wait for the
// web process's answer (the asynchronous queries, and the editor state whose arrival runs selectionDidChange), since
// the work being measured happens as that answer comes in; the page's own work is the same whatever the view's code.
//
// Shapes and the paths of the view layer they reach:
//   MouseMoveStream     mouseMoved: with and without modifiers, over the page and outside the view, with no focus,
//                       with a focused editable (the text input context), and with a composition under way.
//   MouseClickSequence  mouseDown:, mouseDragged:, mouseUp:, mouseEntered:, mouseExited:, acceptsFirstMouse:; single,
//                       double and triple clicks, a drag selection, a shift-click, a click in a text field, and a
//                       click during a composition (the events held until the input context answers).
//   ScrollWheelStream   scrollWheel: with MayBegin, Began, Changed, Ended, momentum Begin, Continue, End, and plain
//                       wheel events with no phase.
//   ScrollWheelSwipe    the same with back-forward navigation gestures enabled and horizontal deltas (the swipe
//                       controller sees each event first).
//   KeyDownTyping       keyDown: through interpretKeyEvents to insertText: and doCommandBySelector: (letters, shifted
//                       letters, space, return, delete, arrows with option and shift, control-key bindings),
//                       keyUp:, and flagsChanged: including the key codes the view drops.
//   KeyEquivalent       performKeyEquivalent: for command and plain keys, and its answers.
//   TextInputQueries    the NSTextInputClient queries from the cached editor state and their asynchronous forms,
//                       before, during and after a composition with plain and attributed marked text.
//   ResizeLoop          setFrameSize: under each layout mode and view scale, and the layout mode and scale changes.
//   SelectionChange     the editor state updates that follow selection commands and script, in editable text, a text
//                       field and non-editable content.
//   ValidateUserInterfaceItemSweep  validateUserInterfaceItem: for the editing selectors as menu items, toolbar
//                       items and plain items, in three selection states, with two items for one command in flight.
//   IgnoredEvents       the events dropped while the view ignores mouse moves, non-wheel events or all events.
//   CorrectOrderInputMethod  keyDown: and keyUp: with an input method that answers after the event returns, under the
//                       correct-key-event-order preference: key ups held while a reply is in flight (the holding tank,
//                       taking the first held event), composition, commit and replacement text, and unhandled keys.
//   DragPromisedFiles   dragging entered, updated and exited, performDragOperation with the legacy file promise, with
//                       NSFilePromiseReceiver and with pasteboard file names, and the naming of a promised image.
//   WindowChanges       viewWillMoveToWindow:/viewDidMoveToWindow (to no window, to another window, deferred and
//                       prepared moves), the key, main, screen, miniaturize and order notifications, and occlusion.
//   StartUp             nothing.
//
// The checksum is FNV-1a over what the view leaves visible: the page's log of what it received (key, input,
// composition and click events, the last mouse position and the hovered element, its text and selection), the answers
// of each query and validation, the menu items' states after the replies, and the frame, layout mode and scale.
//
// The checksum holds only what does not depend on time: see WKWebViewMacBenchInputs.h. Not reached: the PDF HUDs, the
// Touch Bar, the context menu (each would wait for a person or needs a plug-in), a drag out to another application,
// and the view going away while an input method's reply or a prepared move is in flight.

namespace TestWebKitAPI {
namespace WKWebViewMacBench {

// Checksums of the Objective-C++ view layer's output. A change that moves one is a change of behavior; the failure
// message prints the value seen.
static constexpr uint64_t recordedMouseMoveStream = 0x7e23cfa57ca5712dull;
static constexpr uint64_t recordedMouseClickSequence = 0x4461225b30225ba2ull;
static constexpr uint64_t recordedScrollWheelStream = 0x5e5d4134645497ccull;
static constexpr uint64_t recordedScrollWheelSwipe = 0x0dfe86dd58928664ull;
static constexpr uint64_t recordedKeyDownTyping = 0xa23bd1d2ab13836dull;
static constexpr uint64_t recordedKeyEquivalent = 0x70490abb5e845ca1ull;
static constexpr uint64_t recordedTextInputQueries = 0x773bfe9c00036139ull;
static constexpr uint64_t recordedResizeLoop = 0xaf9112b82a4b73d7ull;
static constexpr uint64_t recordedSelectionChange = 0xf17acd5a170f0425ull;
static constexpr uint64_t recordedValidateUserInterfaceItemSweep = 0xf2d8196db6673400ull;
static constexpr uint64_t recordedIgnoredEvents = 0x5dc800162cf30da6ull;
static constexpr uint64_t recordedCorrectOrderInputMethod = 0x65598c930e5c4733ull;
static constexpr uint64_t recordedDragPromisedFiles = 0xe9e5540ab1bfccedull;
static constexpr uint64_t recordedWindowChanges = 0x6eda31b999162b4cull;

// Passes in the timed mode: fixed, so a slower view costs more cycles than a wall-clock cutoff would. About two
// seconds each.
static constexpr unsigned timedPassesMouseMoveStream = 60;
static constexpr unsigned timedPassesMouseClickSequence = 25;
static constexpr unsigned timedPassesScrollWheelStream = 4;
static constexpr unsigned timedPassesScrollWheelSwipe = 6;
static constexpr unsigned timedPassesKeyDownTyping = 40;
static constexpr unsigned timedPassesKeyEquivalent = 80;
static constexpr unsigned timedPassesTextInputQueries = 20;
static constexpr unsigned timedPassesResizeLoop = 30;
static constexpr unsigned timedPassesSelectionChange = 12;
static constexpr unsigned timedPassesValidateUserInterfaceItemSweep = 30;
static constexpr unsigned timedPassesIgnoredEvents = 6;
static constexpr unsigned timedPassesCorrectOrderInputMethod = 30;
static constexpr unsigned timedPassesDragPromisedFiles = 5;
static constexpr unsigned timedPassesWindowChanges = 8;

using ShapeFunction = void (*)(Rig&, Pass&);

static id<NSTextInputClient> textInput(Rig& rig) { return (id<NSTextInputClient>)rig.webView.get(); }

static NSRange noRange() { return NSMakeRange(NSNotFound, 0); }

// ---- MouseMoveStream ----

static void mouseMoveShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    Lcg random(41);
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    for (unsigned burst = 0; burst < 12 && !pass.failure; ++burst) {
        if (burst == 0 && !evaluate(view, @"blurAll()"))
            pass.fail("blurAll did not complete");
        if (burst == 6 && !evaluate(view, @"setSel(2, 2)"))
            pass.fail("setSel did not complete");
        if (burst == 9) {
            // A composition under way: moves go through the input context.
            [textInput(rig) setMarkedText:@"ka" selectedRange:NSMakeRange(2, 0) replacementRange:noRange()];
            drain(view);
        }
        unsigned count = random.range(6, 14);
        for (unsigned i = 0; i < count; ++i) {
            CGFloat x = random.range(0, 799);
            CGFloat y = random.range(0, 599);
            if (burst % 4 == 3 && i % 5 == 4) {
                // Outside the view.
                x = i % 2 ? -20 : x;
                y = i % 2 ? y : 640;
            }
            NSEventModifierFlags flags = 0;
            switch (random.range(0, 5)) {
            case 0: flags = NSEventModifierFlagShift; break;
            case 1: flags = NSEventModifierFlagOption; break;
            case 2: flags = NSEventModifierFlagCommand | NSEventModifierFlagShift; break;
            default: break;
            }
            // Over the three boxes about every third move, so the hovered element changes.
            if (i % 3 == 2) {
                x = 20 + 120 * random.range(0, 2) + random.range(5, 95);
                y = 220 + random.range(5, 55);
            }
            NSEvent *event = mouseEvent(view, NSEventTypeMouseMoved, x, y, flags, 0);
            timed(pass, [&] { [view mouseMoved:event]; });
        }
        if (!drainMouse(view)) {
            pass.fail("pending mouse events did not drain within stepTimeout");
            return;
        }
        RetainPtr state = rig.hashPageState(pass);
        if (state && ![state hasPrefix:@"#-1,-1,0#"])
            ++pass.signals;
    }
}

// ---- MouseClickSequence ----

static void click(Rig& rig, Pass& pass, CGFloat x, CGFloat y, NSEventModifierFlags flags, unsigned count)
{
    TestWKWebView *view = rig.webView.get();
    for (unsigned n = 1; n <= count; ++n) {
        NSEvent *down = mouseEvent(view, NSEventTypeLeftMouseDown, x, y, flags, n);
        NSEvent *up = mouseEvent(view, NSEventTypeLeftMouseUp, x, y, flags, n);
        timed(pass, [&] { [view mouseDown:down]; });
        timed(pass, [&] { [view mouseUp:up]; });
    }
}

static void clickGesture(Rig& rig, Pass& pass, Lcg& random, unsigned kind)
{
    TestWKWebView *view = rig.webView.get();
    CGFloat x = random.range(40, 400);
    switch (kind % 9) {
    case 0: // A box.
        click(rig, pass, 20 + 120 * random.range(0, 2) + 50, 250, 0, 1);
        break;
    case 1: // A word, by a double click.
        click(rig, pass, x, 45, 0, 2);
        break;
    case 2: // A paragraph, by a triple click.
        click(rig, pass, x, 79, 0, 3);
        break;
    case 3: { // A drag selection.
        NSEvent *down = mouseEvent(view, NSEventTypeLeftMouseDown, 40, 45, 0, 1);
        timed(pass, [&] { [view mouseDown:down]; });
        for (unsigned i = 1; i <= 4; ++i) {
            NSEvent *drag = mouseEvent(view, NSEventTypeLeftMouseDragged, 40 + 60 * i, 45 + 17 * (i / 2), 0, 1);
            timed(pass, [&] { [view mouseDragged:drag]; });
        }
        NSEvent *up = mouseEvent(view, NSEventTypeLeftMouseUp, 280, 62, 0, 1);
        timed(pass, [&] { [view mouseUp:up]; });
        break;
    }
    case 4: // A shift-click extends the selection.
        click(rig, pass, x, 62, NSEventModifierFlagShift, 1);
        break;
    case 5: // The text field.
        click(rig, pass, 30 + random.range(0, 200), 165, 0, 1);
        break;
    case 6: // A click during a composition: the input context holds the event until it answers.
        [textInput(rig) setMarkedText:@"ni" selectedRange:NSMakeRange(2, 0) replacementRange:noRange()];
        drain(view);
        click(rig, pass, x, 45, 0, 1);
        break;
    case 7: { // Enter, click with Option, exit.
        NSEvent *enter = mouseEvent(view, NSEventTypeMouseEntered, 100, 250, 0, 0);
        NSEvent *exit = mouseEvent(view, NSEventTypeMouseExited, 100, 250, 0, 0);
        timed(pass, [&] { [view mouseEntered:enter]; });
        click(rig, pass, 100, 250, NSEventModifierFlagOption, 1);
        timed(pass, [&] { [view mouseExited:exit]; });
        break;
    }
    default: { // The first click of an inactive window.
        NSEvent *down = mouseEvent(view, NSEventTypeLeftMouseDown, 60, 250, 0, 1);
        BOOL accepts = NO;
        timed(pass, [&] { accepts = [view acceptsFirstMouse:down]; });
        pass.checksum.hash(accepts);
        click(rig, pass, 60, 250, 0, 1);
        break;
    }
    }
    if (!drainMouse(view) || !drain(view)) {
        pass.fail("pending mouse events did not drain within stepTimeout");
        return;
    }
    RetainPtr state = rig.hashPageState(pass);
    if (state && [state hasPrefix:@"md:"])
        ++pass.signals;
}

static void mouseClickShape(Rig& rig, Pass& pass)
{
    Lcg random(42);
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    for (unsigned i = 0; i < 27 && !pass.failure; ++i)
        clickGesture(rig, pass, random, i);
}

// ---- Scroll wheel ----

static constexpr auto noScrollPhase = static_cast<CGScrollPhase>(0);

static void wheel(Rig& rig, Pass& pass, CGFloat x, CGFloat y, int dx, int dy, CGScrollPhase phase, CGMomentumScrollPhase momentum)
{
    TestWKWebView *view = rig.webView.get();
    timed(pass, [&] {
        [view wheelEventAtPoint:inWindow(view, x, y) wheelDelta:CGSizeMake(dx, dy) phase:phase momentumPhase:momentum];
    });
}

// The page starts at 1000 and each gesture alternates direction, so the root scroller stays inside its range with no
// rubber band. The checksum holds each gesture's direction (the sign of the position's change).
static void scrollGesture(Rig& rig, Pass& pass, Lcg& random, unsigned gesture, bool horizontal, unsigned kind)
{
    CGFloat x = 100 + 300 * (gesture % 2), y = 300;
    int sign = gesture % 2 ? 1 : -1;
    auto send = [&](int delta, CGScrollPhase phase, CGMomentumScrollPhase momentum) {
        wheel(rig, pass, x, y, horizontal ? delta : 0, horizontal ? 0 : delta, phase, momentum);
    };
    RetainPtr before = rig.settledPosition(pass);
    if (!before)
        return;
    switch (kind % 3) {
    case 0: { // A trackpad gesture with no momentum.
        send(0, kCGScrollPhaseMayBegin, kCGMomentumScrollPhaseNone);
        unsigned count = random.range(8, 20);
        for (unsigned i = 0; i < count; ++i)
            send(sign * random.range(2, 12), i ? kCGScrollPhaseChanged : kCGScrollPhaseBegan, kCGMomentumScrollPhaseNone);
        send(0, kCGScrollPhaseEnded, kCGMomentumScrollPhaseNone);
        break;
    }
    case 1: { // A gesture followed by momentum.
        unsigned count = random.range(5, 12);
        for (unsigned i = 0; i < count; ++i)
            send(sign * random.range(4, 12), i ? kCGScrollPhaseChanged : kCGScrollPhaseBegan, kCGMomentumScrollPhaseNone);
        send(0, kCGScrollPhaseEnded, kCGMomentumScrollPhaseNone);
        int delta = random.range(10, 20);
        unsigned momentumCount = random.range(10, 25);
        for (unsigned i = 0; i < momentumCount; ++i) {
            send(sign * delta, noScrollPhase, i ? kCGMomentumScrollPhaseContinue : kCGMomentumScrollPhaseBegin);
            delta = delta * 9 / 10;
        }
        send(0, noScrollPhase, kCGMomentumScrollPhaseEnd);
        break;
    }
    default: { // A wheel with no phases.
        unsigned count = random.range(4, 10);
        for (unsigned i = 0; i < count; ++i)
            send(sign * random.range(3, 15), noScrollPhase, kCGMomentumScrollPhaseNone);
        break;
    }
    }
    RetainPtr after = rig.settledPosition(pass);
    if (!after)
        return;
    NSInteger from = [[before componentsSeparatedByString:@","][horizontal ? 1 : 0] integerValue];
    NSInteger to = [[after componentsSeparatedByString:@","][horizontal ? 1 : 0] integerValue];
    pass.checksum.hashSigned((to > from) - (to < from));
    if (to != from)
        ++pass.signals;
}

static void scrollWheelShape(Rig& rig, Pass& pass)
{
    Lcg random(43);
    if (!rig.resetPage() || !evaluate(rig.webView.get(), @"window.scrollTo(0, 1000); 1")) {
        pass.fail("the page did not reset");
        return;
    }
    for (unsigned gesture = 0; gesture < 6 && !pass.failure; ++gesture)
        scrollGesture(rig, pass, random, gesture, false, gesture / 2 + gesture);
}

static void scrollWheelSwipeShape(Rig& rig, Pass& pass)
{
    Lcg random(44);
    rig.webView.get().allowsBackForwardNavigationGestures = YES;
    if (!rig.resetPage() || !evaluate(rig.webView.get(), @"window.scrollTo(0, 1000); 1")) {
        pass.fail("the page did not reset");
        return;
    }
    // Horizontal gestures, which the swipe controller considers, and vertical ones, which it passes on.
    for (unsigned gesture = 0; gesture < 6 && !pass.failure; ++gesture)
        scrollGesture(rig, pass, random, gesture, gesture % 2, gesture);
    rig.webView.get().allowsBackForwardNavigationGestures = NO;
}

// ---- Keys ----

static void typingScript(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    Lcg random(45);
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    unsigned sent = 0;
    for (unsigned i = 0; i < 140 && !pass.failure; ++i) {
        unsigned kind = random.range(0, 19);
        if (kind < 9) {
            keyDownUp(view, pass, letterKey(random, 0));
        } else if (kind < 11) {
            // Shift down, a shifted letter, shift up: flagsChanged: and key events with the flag.
            NSEvent *shiftDown = keyEvent(view, NSEventTypeFlagsChanged, @"", @"", 56, NSEventModifierFlagShift);
            timed(pass, [&] { [view flagsChanged:shiftDown]; });
            keyDownUp(view, pass, letterKey(random, NSEventModifierFlagShift));
            NSEvent *shiftUp = keyEvent(view, NSEventTypeFlagsChanged, @"", @"", 56, 0);
            timed(pass, [&] { [view flagsChanged:shiftUp]; });
        } else if (kind < 13) {
            keyDownUp(view, pass, namedKey(10 + (i % 3 == 0 ? 8 : 0), 0)); // space or return
        } else if (kind < 14) {
            keyDownUp(view, pass, namedKey(4, 0)); // delete
        } else if (kind < 15) {
            keyDownUp(view, pass, namedKey(random.range(0, 3), 0));
        } else if (kind < 16) {
            keyDownUp(view, pass, namedKey(random.range(0, 1), NSEventModifierFlagOption)); // moveWordLeft: and Right:
        } else if (kind < 17) {
            keyDownUp(view, pass, namedKey(random.range(0, 3), NSEventModifierFlagShift)); // ...AndModifySelection:
        } else if (kind < 18) {
            // Control bindings: a, e, k, f, b, n, p -> moveToBeginningOfParagraph: and so on.
            static constexpr unsigned short codes[] = { 0, 14, 40, 3, 11, 45, 35 };
            static constexpr char letters[] = { 'a', 'e', 'k', 'f', 'b', 'n', 'p' };
            unsigned which = random.range(0, 6);
            unichar control = letters[which] - 'a' + 1;
            unichar plain = letters[which];
            keyDownUp(view, pass, { [NSString stringWithCharacters:&control length:1], [NSString stringWithCharacters:&plain length:1], codes[which], NSEventModifierFlagControl });
        } else if (kind < 19) {
            keyDownUp(view, pass, namedKey(random.range(5, 7), 0), false); // forward delete, home, end: down only, then repeat-free
        } else {
            // The key codes flagsChanged: drops: 0, 10 and 63 (fn).
            static constexpr unsigned short dropped[] = { 0, 10, 63 };
            NSEvent *event = keyEvent(view, NSEventTypeFlagsChanged, @"", @"", dropped[random.range(0, 2)], NSEventModifierFlagFunction);
            timed(pass, [&] { [view flagsChanged:event]; });
        }
        if (i % 35 == 34) {
            sendSentinel(view, pass, sent);
            if (!waitSentinel(view, sent)) {
                pass.fail("the key events were not handled within the wait");
                return;
            }
            RetainPtr state = rig.hashPageState(pass);
            if (state && [state hasPrefix:@"kd:"])
                ++pass.signals;
        }
    }
    sendSentinel(view, pass, sent);
    if (!waitSentinel(view, sent) || !drain(view)) {
        pass.fail("the key events were not handled within the wait");
        return;
    }
    // The selection the editing commands left, as the view reports it.
    NSRange selected = [textInput(rig) selectedRange];
    pass.checksum.hashRange(selected);
    rig.hashPageState(pass);
}

static void keyEquivalentShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    Lcg random(46);
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    // Typing first, so the equivalents act on text.
    unsigned sent = 0;
    for (unsigned i = 0; i < 20; ++i)
        keyDownUp(view, pass, letterKey(random, 0));
    sendSentinel(view, pass, sent);
    if (!waitSentinel(view, sent)) {
        pass.fail("the key events were not handled within the wait");
        return;
    }
    // Command-A (select all), command-arrows (move to line boundaries), command-shift-arrows, an unbound command key,
    // a plain letter and Escape: each answer is the view's, and what the page sees follows.
    struct Equivalent {
        NSString *characters;
        unsigned short code;
        NSEventModifierFlags flags;
    };
    const Equivalent equivalents[] = {
        { @"a", 0, NSEventModifierFlagCommand },
        { functionKey(NSLeftArrowFunctionKey), 123, NSEventModifierFlagCommand | NSEventModifierFlagFunction | NSEventModifierFlagNumericPad },
        { functionKey(NSRightArrowFunctionKey), 124, NSEventModifierFlagCommand | NSEventModifierFlagShift | NSEventModifierFlagFunction | NSEventModifierFlagNumericPad },
        { @"q", 12, NSEventModifierFlagCommand | NSEventModifierFlagOption | NSEventModifierFlagControl },
        { @"b", 11, 0 },
        { @"\x1b", 53, 0 },
    };
    for (unsigned round = 0; round < 3 && !pass.failure; ++round) {
        for (auto& equivalent : equivalents) {
            NSEvent *event = keyEvent(view, NSEventTypeKeyDown, equivalent.characters, equivalent.characters, equivalent.code, equivalent.flags);
            BOOL handled = NO;
            timed(pass, [&] { handled = [view performKeyEquivalent:event]; });
            pass.checksum.hash(handled);
            if (!drain(view)) {
                pass.fail("the page did not answer after a key equivalent");
                return;
            }
        }
        NSRange selected = [textInput(rig) selectedRange];
        pass.checksum.hashRange(selected);
        RetainPtr state = rig.hashPageState(pass);
        if (state && [state containsString:@"kd:"])
            ++pass.signals;
    }
}

// ---- NSTextInputClient ----

static void hashAttributed(Pass& pass, NSAttributedString *string, NSRange actual)
{
    pass.checksum.hashNSString(string.string);
    pass.checksum.hash(string.length);
    pass.checksum.hashRange(actual);
    if (string.length) {
        NSArray *names = [[string attributesAtIndex:0 effectiveRange:nil].allKeys sortedArrayUsingSelector:@selector(compare:)];
        pass.checksum.hash(names.count);
        for (NSString *name in names)
            pass.checksum.hashNSString(name);
    }
}

// Rects come back in screen coordinates: hash them in the web view's.
static NSRect inView(Rig& rig, NSRect screenRect)
{
    TestWKWebView *view = rig.webView.get();
    return [view convertRect:[view.window convertRectFromScreen:screenRect] fromView:nil];
}

static NSPoint screenPoint(Rig& rig, CGFloat x, CGFloat y)
{
    TestWKWebView *view = rig.webView.get();
    return [view.window convertPointToScreen:inWindow(view, x, y)];
}

static const NSRange queryRanges[] = { { 0, 9 }, { 4, 5 }, { 40, 100 }, { NSNotFound, 0 }, { 0, 0 }, { 2, 1 } };
static const NSPoint queryPoints[] = { { 30, 45 }, { 100, 45 }, { 400, 45 }, { 700, 500 }, { 10, 79 } };

// The synchronous queries that have a body: WebViewImpl's other synchronous forms assert in Debug, so only
// selectedRange (a stub that answers NSNotFound) and validAttributesForMarkedText are called.
static void syncQueries(Rig& rig, Pass& pass)
{
    id<NSTextInputClient> client = textInput(rig);
    NSRange selected;
    timed(pass, [&] { selected = [client selectedRange]; });
    pass.checksum.hashRange(selected);
    pass.checksum.hash([client validAttributesForMarkedText].count);
}

// The asynchronous forms: each waits for its answer, which must equal the synchronous one.
static void asyncQueries(Rig& rig, Pass& pass)
{
    id client = rig.webView.get();
    auto wait = [&](bool& done) {
        if (!Util::runFor(&done, stepTimeout))
            pass.fail("an asynchronous query did not answer within stepTimeout");
    };
    {
        __block bool done = false;
        __block NSRange result = noRange();
        {
            Timed timing(pass);
            [client selectedRangeWithCompletionHandler:^(NSRange range) {
                result = range;
                done = true;
            }];
            wait(done);
        }
        pass.checksum.hashRange(result);
    }
    {
        __block bool done = false;
        __block NSRange result = noRange();
        {
            Timed timing(pass);
            [client markedRangeWithCompletionHandler:^(NSRange range) {
                result = range;
                done = true;
            }];
            wait(done);
        }
        pass.checksum.hashRange(result);
    }
    {
        __block bool done = false;
        __block BOOL result = NO;
        {
            Timed timing(pass);
            [client hasMarkedTextWithCompletionHandler:^(BOOL value) {
                result = value;
                done = true;
            }];
            wait(done);
        }
        pass.checksum.hash(result);
    }
    {
        __block bool done = false;
        __block BOOL result = NO;
        {
            Timed timing(pass);
            [client isMarkedTextRequiredForCompositionWithCompletionHandler:^(BOOL value) {
                result = value;
                done = true;
            }];
            wait(done);
        }
        pass.checksum.hash(result);
    }
    for (auto range : queryRanges) {
        {
            __block bool done = false;
            __block RetainPtr<NSAttributedString> string;
            __block NSRange actual = { 7, 7 };
            {
                Timed timing(pass);
                [client attributedSubstringForProposedRange:range completionHandler:^(NSAttributedString *value, NSRange actualRange) {
                    string = value;
                    actual = actualRange;
                    done = true;
                }];
                wait(done);
            }
            hashAttributed(pass, string.get(), actual);
        }
        {
            __block bool done = false;
            __block NSRect rect = NSZeroRect;
            __block NSRange actual = { 7, 7 };
            {
                Timed timing(pass);
                [client firstRectForCharacterRange:range completionHandler:^(NSRect value, NSRange actualRange) {
                    rect = value;
                    actual = actualRange;
                    done = true;
                }];
                wait(done);
            }
            pass.checksum.hashRect(inView(rig, rect));
            pass.checksum.hashRange(actual);
        }
    }
    for (auto point : queryPoints) {
        __block bool done = false;
        __block NSUInteger result = 0;
        NSPoint screen = screenPoint(rig, point.x, point.y);
        {
            Timed timing(pass);
            [client characterIndexForPoint:screen completionHandler:^(NSUInteger index) {
                result = index;
                done = true;
            }];
            wait(done);
        }
        pass.checksum.hash(result == NSNotFound ? ~0ull : result);
    }
    {
        // Answered at once with an empty rect.
        __block bool done = false;
        __block NSRect result = NSMakeRect(1, 1, 1, 1);
        {
            Timed timing(pass);
            [client unionRectForCharacterRange:NSMakeRange(0, 4) completionHandler:^(NSRect value) {
                result = value;
                done = true;
            }];
            wait(done);
        }
        pass.checksum.hashRect(result);
    }
}

static NSAttributedString *markedAttributedText()
{
    NSMutableAttributedString *text = [[[NSMutableAttributedString alloc] initWithString:@"nihon"] autorelease];
    [text addAttribute:NSUnderlineStyleAttributeName value:@(NSUnderlineStyleSingle) range:NSMakeRange(0, 2)];
    [text addAttribute:NSMarkedClauseSegmentAttributeName value:@0 range:NSMakeRange(0, 2)];
    [text addAttribute:NSUnderlineStyleAttributeName value:@(NSUnderlineStyleThick) range:NSMakeRange(2, 3)];
    [text addAttribute:NSMarkedClauseSegmentAttributeName value:@1 range:NSMakeRange(2, 3)];
    [text addAttribute:NSBackgroundColorAttributeName value:[NSColor yellowColor] range:NSMakeRange(2, 3)];
    return text;
}

static void textInputShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    id<NSTextInputClient> client = textInput(rig);
    if (!rig.resetPage() || !evaluate(view, @"setSel(4, 9)") || !drain(view)) {
        pass.fail("the page did not reset");
        return;
    }
    // A range selection in the editable.
    syncQueries(rig, pass);
    asyncQueries(rig, pass);
    ++pass.signals;

    // Plain marked text at the selection, then queries with a composition under way.
    timed(pass, [&] { [client setMarkedText:@"ni" selectedRange:NSMakeRange(1, 1) replacementRange:noRange()]; });
    drain(view);
    syncQueries(rig, pass);
    asyncQueries(rig, pass);

    // Attributed marked text replacing the marked range.
    timed(pass, [&] { [client setMarkedText:markedAttributedText() selectedRange:NSMakeRange(3, 0) replacementRange:noRange()]; });
    drain(view);
    syncQueries(rig, pass);
    asyncQueries(rig, pass);

    // Committed, and the replacement ranges of insertText:.
    timed(pass, [&] { [client unmarkText]; });
    drain(view);
    syncQueries(rig, pass);
    timed(pass, [&] { [client insertText:@"X" replacementRange:noRange()]; });
    drain(view);
    timed(pass, [&] { [client insertText:@"YZ" replacementRange:NSMakeRange(0, 3)]; });
    drain(view);
    timed(pass, [&] { [client insertText:[[[NSAttributedString alloc] initWithString:@"W"] autorelease] replacementRange:NSMakeRange(2, 1)]; });
    drain(view);
    syncQueries(rig, pass);
    asyncQueries(rig, pass);

    // A caret, no selection, in the second paragraph, and the text field.
    if (!evaluate(view, @"setSel2(5, 5)") || !drain(view)) {
        pass.fail("the page did not answer");
        return;
    }
    syncQueries(rig, pass);
    asyncQueries(rig, pass);
    if (!evaluate(view, @"setFld(2, 5)") || !drain(view)) {
        pass.fail("the page did not answer");
        return;
    }
    syncQueries(rig, pass);
    asyncQueries(rig, pass);
    // No focus at all.
    if (!evaluate(view, @"blurAll()") || !drain(view)) {
        pass.fail("the page did not answer");
        return;
    }
    syncQueries(rig, pass);
    asyncQueries(rig, pass);
    rig.hashPageState(pass);
}

// ---- ResizeLoop ----

static void hashViewGeometry(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    pass.checksum.hashRect(view.frame);
    pass.checksum.hash(static_cast<uint64_t>(view._layoutMode));
    pass.checksum.hashDouble(view._fixedLayoutSize.width);
    pass.checksum.hashDouble(view._fixedLayoutSize.height);
    pass.checksum.hashDouble(view._viewScale * 1000);
    pass.checksum.hashDouble(view.window.contentView.frame.size.width);
    RetainPtr metrics = evaluate(view, @"[innerWidth, innerHeight, document.documentElement.clientWidth, document.documentElement.clientHeight].join(',')");
    if (!metrics)
        pass.fail("the page's size did not come back");
    pass.checksum.hashNSString(metrics.get());
}

static void resize(Rig& rig, Pass& pass, CGFloat width, CGFloat height)
{
    TestWKWebView *view = rig.webView.get();
    timed(pass, [&] { [view setFrameSize:NSMakeSize(width, height)]; });
    if (!presentationUpdate(view)) {
        pass.fail("no presentation update after a resize");
        return;
    }
    hashViewGeometry(rig, pass);
    ++pass.signals;
}

static void resizeShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    static constexpr CGSize sizes[] = { { 800, 600 }, { 640, 480 }, { 1000, 700 }, { 320, 240 }, { 801, 599 }, { 800, 600 } };
    auto run = [&](_WKLayoutMode mode, CGFloat scale, bool fixedSize) {
        timed(pass, [&] { view._layoutMode = mode; });
        if (fixedSize)
            timed(pass, [&] { view._fixedLayoutSize = CGSizeMake(1024, 768); });
        if (scale != 1)
            timed(pass, [&] { view._viewScale = scale; });
        if (!presentationUpdate(view))
            pass.fail("no presentation update after a layout mode change");
        hashViewGeometry(rig, pass);
        for (auto size : sizes) {
            if (pass.failure)
                return;
            resize(rig, pass, size.width, size.height);
        }
        timed(pass, [&] { view._viewScale = 1; });
    };
    run(_WKLayoutModeViewSize, 1, false);
    run(_WKLayoutModeFixedSize, 1, true);
    run(_WKLayoutModeDynamicSizeComputedFromViewScale, 0.5, false);
    run(_WKLayoutModeDynamicSizeComputedFromViewScale, 2, false);
    run(_WKLayoutModeDynamicSizeComputedFromMinimumDocumentSize, 1, false);
    // Back to the view size, so each pass starts from the same layout mode.
    run(_WKLayoutModeViewSize, 1, false);
}

// ---- SelectionChange ----

static void selectionStep(Rig& rig, Pass& pass, SEL command, NSString *script)
{
    TestWKWebView *view = rig.webView.get();
    // The editor state that follows arrives as the presentation update does; the time is the command, or the
    // script's round trip, and that wait.
    bool ok = true;
    timed(pass, [&] {
        if (command)
            [view performSelector:command withObject:nil];
        else
            ok = !!evaluate(view, script);
        ok = ok && presentationUpdate(view);
    });
    if (!ok) {
        pass.fail("the selection did not update within stepTimeout");
        return;
    }
    RetainPtr state = evaluate(view, @"sel()");
    if (!state) {
        pass.fail("reading the selection did not complete");
        return;
    }
    pass.checksum.hashNSString(state.get());
    NSRange selected = [textInput(rig) selectedRange];
    pass.checksum.hashRange(selected);
    if (![state hasPrefix:@"Caret:"])
        ++pass.signals;
}

static void selectionShape(Rig& rig, Pass& pass)
{
    if (!rig.resetPage() || !evaluate(rig.webView.get(), @"setSel(10, 10)") || !drain(rig.webView.get())) {
        pass.fail("the page did not reset");
        return;
    }
    static const char* const commands[] = {
        "moveRight:", "moveRight:", "moveWordRight:", "moveLeft:", "moveWordLeft:", "moveDown:", "moveUp:",
        "moveToEndOfLine:", "moveToBeginningOfLine:", "moveRightAndModifySelection:", "moveRightAndModifySelection:",
        "moveWordRightAndModifySelection:", "moveDownAndModifySelection:", "moveToEndOfParagraphAndModifySelection:",
        "moveLeft:", "selectWord:", "selectLine:", "selectParagraph:", "moveToBeginningOfDocument:", "selectAll:",
        "moveToEndOfDocument:", "moveWordLeftAndModifySelection:", "deleteBackward:", "deleteForward:", "insertNewline:",
        "insertTab:", "deleteWordBackward:", "moveToBeginningOfDocumentAndModifySelection:", "capitalizeWord:",
        "moveToEndOfDocument:",
    };
    for (auto name : commands) {
        if (pass.failure)
            return;
        selectionStep(rig, pass, NSSelectorFromString([NSString stringWithUTF8String:name]), nil);
    }
    // The page's own selection changes: a range, a caret, the other paragraph, the text field, nothing.
    static NSString *const scripts[] = {
        @"setSel(4, 15)", @"setSel(8, 8)", @"setSel2(3, 12)", @"setFld(0, 5)", @"setFld(5, 5)", @"setSel(0, 44)", @"blurAll()",
        @"setSel(1, 2)",
    };
    for (NSString *script : scripts) {
        if (pass.failure)
            return;
        selectionStep(rig, pass, nullptr, script);
    }
}

// ---- ValidateUserInterfaceItemSweep ----

static NSArray<NSString *> *validatedSelectors()
{
    return @[
        @"copy:", @"cut:", @"paste:", @"pasteAsPlainText:", @"pasteAsRichText:", @"delete:", @"selectAll:", @"undo:", @"redo:",
        @"toggleBold:", @"toggleItalic:", @"underline:", @"alignCenter:", @"alignLeft:", @"alignRight:", @"alignJustified:",
        @"centerSelectionInVisibleArea:", @"showGuessPanel:", @"checkSpelling:", @"changeSpelling:",
        @"toggleContinuousSpellChecking:", @"toggleGrammarChecking:", @"toggleAutomaticSpellingCorrection:",
        @"orderFrontSubstitutionsPanel:", @"toggleSmartInsertDelete:", @"toggleAutomaticQuoteSubstitution:",
        @"toggleAutomaticDashSubstitution:", @"toggleAutomaticLinkDetection:", @"toggleAutomaticTextReplacement:",
        @"uppercaseWord:", @"lowercaseWord:", @"capitalizeWord:", @"stopSpeaking:", @"startSpeaking:",
        @"makeBaseWritingDirectionLeftToRight:", @"makeBaseWritingDirectionRightToLeft:", @"makeTextWritingDirectionLeftToRight:",
        @"indent:", @"outdent:", @"copyFont:", @"pasteFont:", @"performFindPanelAction:", @"performFindPanelAction:",
        @"performFindPanelAction:", @"frobnicate:",
    ];
}

static void validateSweep(Rig& rig, Pass& pass, unsigned state)
{
    TestWKWebView *view = rig.webView.get();
    NSMutableArray *items = [NSMutableArray array];
    NSArray<NSString *> *selectors = validatedSelectors();
    unsigned findTag = 1;
    for (NSString *name in selectors) {
        SEL action = NSSelectorFromString(name);
        NSInteger tag = [name isEqualToString:@"performFindPanelAction:"] ? findTag++ : 0;
        RetainPtr menuItem = adoptNS([[NSMenuItem alloc] initWithTitle:name action:action keyEquivalent:@""]);
        menuItem.get().tag = tag;
        [items addObject:menuItem.get()];
        RetainPtr toolbarItem = adoptNS([[NSToolbarItem alloc] initWithItemIdentifier:name]);
        toolbarItem.get().action = action;
        toolbarItem.get().tag = tag;
        [items addObject:toolbarItem.get()];
        RetainPtr plain = adoptNS([[WMBItem alloc] init]);
        plain.get().action = action;
        plain.get().tag = tag;
        [items addObject:plain.get()];
        // A second menu item for the same command while the first is in flight.
        if (state != 1 && name.length % 3 == 0) {
            RetainPtr again = adoptNS([[NSMenuItem alloc] initWithTitle:name action:action keyEquivalent:@""]);
            [items addObject:again.get()];
        }
    }
    // The answers at once.
    for (id item in items) {
        BOOL valid = NO;
        timed(pass, [&] { valid = [view validateUserInterfaceItem:item]; });
        pass.checksum.hash(valid);
        if ([item isKindOfClass:NSMenuItem.class])
            pass.checksum.hashNSString([item title]);
    }
    // Then the web process's replies set the menu and toolbar items' state.
    if (!drain(view)) {
        pass.fail("the validation replies did not arrive");
        return;
    }
    for (id item in items) {
        if ([item isKindOfClass:NSMenuItem.class]) {
            pass.checksum.hash([item isEnabled]);
            pass.checksum.hashSigned([item state]);
            pass.checksum.hashNSString([item title]);
        } else if ([item isKindOfClass:NSToolbarItem.class])
            pass.checksum.hash([item isEnabled]);
    }
    ++pass.signals;
}

static void validateShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    // No focus; a caret in the editable; a range selection in it.
    if (!evaluate(view, @"blurAll()") || !drain(view)) {
        pass.fail("the page did not answer");
        return;
    }
    validateSweep(rig, pass, 0);
    if (!evaluate(view, @"setSel(6, 6)") || !drain(view)) {
        pass.fail("the page did not answer");
        return;
    }
    validateSweep(rig, pass, 1);
    if (!evaluate(view, @"setSel(4, 15)") || !drain(view)) {
        pass.fail("the page did not answer");
        return;
    }
    validateSweep(rig, pass, 2);
}

// ---- IgnoredEvents ----

static void ignoredShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    Lcg random(47);
    for (unsigned state = 0; state < 4 && !pass.failure; ++state) {
        view._ignoresMouseMoveEvents = state == 1;
        view._ignoresNonWheelEvents = state == 2;
        view._ignoresAllEvents = state == 3;
        if (!rig.resetPage() || !evaluate(view, @"window.scrollTo(0, 1000); 1")) {
            pass.fail("the page did not reset");
            return;
        }
        pass.checksum.hash(state);
        for (unsigned i = 0; i < 6; ++i) {
            NSEvent *move = mouseEvent(view, NSEventTypeMouseMoved, 100 + 30 * i, 250, 0, 0);
            timed(pass, [&] { [view mouseMoved:move]; });
        }
        click(rig, pass, 60 + random.range(0, 40), 250, 0, 1);
        unsigned sent = 0;
        keyDownUp(view, pass, letterKey(random, 0));
        keyDownUp(view, pass, namedKey(random.range(0, 3), 0));
        wheel(rig, pass, 100, 300, 0, -10, kCGScrollPhaseBegan, kCGMomentumScrollPhaseNone);
        wheel(rig, pass, 100, 300, 0, -10, kCGScrollPhaseChanged, kCGMomentumScrollPhaseNone);
        wheel(rig, pass, 100, 300, 0, 0, kCGScrollPhaseEnded, kCGMomentumScrollPhaseNone);
        // Keys are delivered unless the view ignores non-wheel or all events: wait for the sentinel only then.
        bool keysDelivered = state < 2;
        if (keysDelivered) {
            sendSentinel(view, pass, sent);
            if (!waitSentinel(view, sent)) {
                pass.fail("the key events were not handled within the wait");
                return;
            }
        }
        if (!drainMouse(view) || !drain(view)) {
            pass.fail("pending events did not drain within stepTimeout");
            return;
        }
        RetainPtr state2 = rig.hashPageState(pass);
        RetainPtr position = rig.settledPosition(pass);
        if (!position)
            return;
        pass.checksum.hashNSString(position.get());
        if (state2 && [state2 containsString:@"kd:"])
            ++pass.signals;
    }
    view._ignoresMouseMoveEvents = NO;
    view._ignoresNonWheelEvents = NO;
    view._ignoresAllEvents = NO;
}

// ---- CorrectOrderInputMethod ----

static RetainPtr<WMBInputAction> inputAction(NSString *marked, NSString *inserted, NSRange replacement, bool handled)
{
    RetainPtr action = adoptNS([WMBInputAction new]);
    action->markedText = marked;
    action->insertedText = inserted;
    action->selectedRange = marked ? NSMakeRange(marked.length, 0) : NSMakeRange(0, 0);
    action->replacementRange = replacement;
    action->handled = handled;
    return action;
}

// Waits until the input method has answered `count` more scripted key downs than `before`, and every key down it
// has received, scripted or not; bounded.
static bool waitForReplies(WMBInputContext *context, NSUInteger before, NSUInteger count)
{
    for (unsigned attempt = 0; attempt < 600; ++attempt) {
        if (context->completed >= before + count && context->completed >= context->received)
            return true;
        Util::runFor(5_ms);
    }
    return false;
}

// KeyDownTyping with an input method answering after the event returns, under the preference that makes key events
// follow the input method's reply: key ups sent while a key down's reply is in flight are held and released in order
// (the holding tank, and takeFirst when the reply arrives); a key up with nothing in flight goes on at once.
static void correctOrderShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    WMBInputContext *context = [(WMBInputWebView *)view mockContext];
    Lcg random(53);
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    [context->eventLog removeAllObjects];
    NSRange none = noRange();
    unsigned sent = 0; // the page counts sentinels from reset()
    auto scriptRound = [&](std::initializer_list<RetainPtr<WMBInputAction>> script, auto&& send) {
        for (auto& action : script)
            [context->actions addObject:action.get()];
        NSUInteger before = context->completed;
        send();
        if (!waitForReplies(context, before, script.size())) {
            pass.fail("the input method's replies did not arrive within the wait");
            return;
        }
        sendSentinel(view, pass, sent);
        if (!waitSentinel(view, sent) || !drain(view)) {
            pass.fail("the key events were not handled within the wait");
            return;
        }
        RetainPtr state = rig.hashPageState(pass);
        if (state && ![state hasPrefix:@"#"])
            ++pass.signals;
        pass.checksum.hashNSString([context->eventLog componentsJoinedByString:@","]);
        [context->eventLog removeAllObjects];
        pass.checksum.hashRange([textInput(rig) selectedRange]);
        pass.checksum.hash(context->scripted);
    };
    auto downUp = [&](bool up = true) { keyDownUp(view, pass, letterKey(random, 0), up); };
    auto keyUpOnly = [&] {
        Key key = letterKey(random, 0);
        timed(pass, [&] { [view keyUp:keyEvent(view, NSEventTypeKeyUp, key.characters, key.plain, key.code, key.flags)]; });
    };
    // One key at a time: each key up follows its key down at once and is held until the reply.
    scriptRound({ inputAction(@"n", nil, none, true), inputAction(@"ni", nil, none, true), inputAction(@"你", nil, none, true), inputAction(nil, @"你", none, true) }, [&] {
        for (unsigned i = 0; i < 4; ++i)
            downUp();
    });
    // Two key downs before either reply, then both key ups: the second key down finds the first still in flight.
    scriptRound({ inputAction(nil, @"v", none, true), inputAction(nil, @"vi", NSMakeRange(0, 1), true) }, [&] {
        Key first = letterKey(random, 0);
        Key second = letterKey(random, 0);
        timed(pass, [&] { [view keyDown:keyEvent(view, NSEventTypeKeyDown, first.characters, first.plain, first.code, first.flags)]; });
        timed(pass, [&] { [view keyDown:keyEvent(view, NSEventTypeKeyDown, second.characters, second.plain, second.code, second.flags)]; });
        timed(pass, [&] { [view keyUp:keyEvent(view, NSEventTypeKeyUp, first.characters, first.plain, first.code, first.flags)]; });
        timed(pass, [&] { [view keyUp:keyEvent(view, NSEventTypeKeyUp, second.characters, second.plain, second.code, second.flags)]; });
    });
    // A key up with nothing in flight, then a key the input method does not handle (its text is also committed).
    scriptRound({ inputAction(nil, @"x", none, false) }, [&] {
        keyUpOnly();
        downUp();
    });
    // A dead key and its completion, with the key ups sent late (after the replies).
    scriptRound({ inputAction(@"´", nil, none, true), inputAction(nil, @"é", none, true) }, [&] {
        downUp(false);
        downUp(false);
        Util::runFor(20_ms);
        keyUpOnly();
        keyUpOnly();
    });
    // Keys with no script: the input method declines them, so they take the ordinary path.
    scriptRound({ }, [&] {
        downUp();
        keyDownUp(view, pass, namedKey(random.range(0, 3), 0));
    });
    rig.hashPageState(pass);
}

// ---- DragPromisedFiles ----

#if ENABLE(DRAG_SUPPORT)
// One drag from the page position (sx, sy) to (ex, ey). The page's log, the drag operation the view last answered and,
// when asked, the files the drag promised (the names and sizes; the files are removed after) go into the checksum.
static void dragRun(Rig& rig, Pass& pass, CGFloat sx, CGFloat sy, CGFloat ex, CGFloat ey, bool receiveFiles)
{
    TestWKWebView *view = rig.webView.get();
    DragAndDropSimulator *simulator = rig.simulator.get();
    timed(pass, [&] {
        [simulator runFrom:inWindow(view, sx, sy) to:inWindow(view, ex, ey)];
    });
    if (!drain(view)) {
        pass.fail("the page did not answer after a drag");
        return;
    }
    // The page's log can still grow after the drag returns (the drop's files and dragend arrive from the web process on
    // their own schedule): read it once its length has settled. The length is not hashed, so it does not enter the
    // checksum; the log is, below.
    {
        Pass settling;
        rig.settledValue(settling, @"L.length");
        if (settling.failure) {
            pass.fail(settling.failure);
            return;
        }
    }
    RetainPtr state = rig.hashPageState(pass);
    if (state && [state containsString:@"dr:"])
        ++pass.signals;
    pass.checksum.hash(static_cast<uint64_t>([simulator currentDragOperation]));
    for (NSString *type in @[ NSPasteboardTypeString, NSPasteboardTypeHTML, NSPasteboardTypeURL, NSFilenamesPboardType, NSFilesPromisePboardType, NSPasteboardTypeFileURL ])
        pass.checksum.hash([simulator containsDraggedType:type]);
    if (receiveFiles) {
        RetainPtr<NSArray<NSURL *>> received = [simulator receivePromisedFiles];
        pass.checksum.hash(received.get().count);
        for (NSURL *url in received.get()) {
            pass.checksum.hashNSString(url.lastPathComponent);
            NSNumber *size = nil;
            [url getResourceValue:&size forKey:NSURLFileSizeKey error:nil];
            pass.checksum.hash(size.unsignedLongLongValue);
            [[NSFileManager defaultManager] removeItemAtURL:url error:nil];
        }
    }
}
#endif

// The drag-and-drop paths: dragging entered, updated and exited (a drop over the zone and a drag that ends outside
// it), performDragOperation with pasteboard files, with the legacy promise (file names and types) and with
// NSFilePromiseReceiver, and the naming of a promised image dragged out of the page.
static void dragShape(Rig& rig, Pass& pass)
{
#if ENABLE(DRAG_SUPPORT)
    TestWKWebView *view = rig.webView.get();
    DragAndDropSimulator *simulator = rig.simulator.get();
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    RetainPtr files = promisedFileURLs();
    [simulator clearExternalDragInformation];
    // Out of the page: the image (with its promised file), a text selection and a link, onto the zone.
    dragRun(rig, pass, 60, 60, 150, 270, true);
    if (!evaluate(view, @"selectText()") || !drain(view)) {
        pass.fail("the text did not select");
        return;
    }
    dragRun(rig, pass, 200, 35, 150, 270, false);
    dragRun(rig, pass, 370, 28, 150, 270, false);
    // The image dragged to where the page refuses the drop: dragging exited.
    dragRun(rig, pass, 60, 60, 600, 500, true);
    // Into the page: promised files (the legacy promise and NSFilePromiseReceiver), to the zone and to a refusing spot.
    [simulator clearExternalDragInformation];
    [simulator writePromisedFiles:files.get()];
    dragRun(rig, pass, 0, 0, 150, 270, false);
    dragRun(rig, pass, 0, 0, 600, 500, false);
    [simulator clearExternalDragInformation];
    [simulator writePromisedFilesWithWebArchive:files.get()];
    dragRun(rig, pass, 0, 0, 150, 270, false);
    // Files on the drag pasteboard (the legacy file names, read under a file coordinator).
    [simulator clearExternalDragInformation];
    [simulator writeFiles:files.get()];
    dragRun(rig, pass, 0, 0, 150, 270, false);
    [simulator clearExternalDragInformation];
#else
    pass.fail("drag support is not enabled");
#endif
}

// ---- WindowChanges ----

static void post(Pass& pass, NSWindow *window, NSNotificationName name, NSDictionary *info = nil)
{
    timed(pass, [&] {
        [[NSNotificationCenter defaultCenter] postNotificationName:name object:window userInfo:info];
    });
}

// The page's visibility and focus state once settled, and what its events logged on the way.
static void observeWindow(Rig& rig, Pass& pass, unsigned step)
{
    pass.checksum.hash(step);
    RetainPtr state = rig.settledValue(pass, @"wstate()");
    RetainPtr events = evaluate(rig.webView.get(), @"wdump()");
    if (!state || !events) {
        pass.fail("reading the page's window state did not complete within stepTimeout");
        return;
    }
    RetainPtr<NSString> log = [[events componentsSeparatedByString:@"#"] firstObject];
    pass.checksum.hashNSString(log.get());
    if (log.get().length)
        ++pass.signals;
}

// What a view's window does to it: the key, main, miniaturize, screen, occlusion and full-screen notifications, real
// ordering and key changes, and moves to no window and to another window, in and out of deferred window changes.
static void windowChangesShape(Rig& rig, Pass& pass)
{
    TestWKWebView *view = rig.webView.get();
    NSWindow *window = view.window;
    NSView *container = view.superview;
    unsigned step = 0;
    if (!rig.resetPage()) {
        pass.fail("the page did not reset");
        return;
    }
    evaluate(view, @"wdump()");

    // Notifications the view observes, posted for the window.
    static NSNotificationName const names[] = {
        NSWindowDidResignKeyNotification, NSWindowDidBecomeKeyNotification,
        NSWindowDidResignMainNotification, NSWindowDidBecomeMainNotification,
        NSWindowDidMiniaturizeNotification, NSWindowDidDeminiaturizeNotification,
        @"NSWindowDidOrderOffScreenNotification", @"NSWindowDidOrderOnScreenNotification", // SPI names
        NSWindowDidMoveNotification, NSWindowDidResizeNotification, NSWindowDidChangeScreenNotification,
        NSWindowDidChangeOcclusionStateNotification,
        NSWindowWillBeginSheetNotification, NSWindowDidEndSheetNotification,
        NSWindowWillEnterFullScreenNotification, NSWindowDidEnterFullScreenNotification,
        NSWindowWillExitFullScreenNotification, NSWindowDidExitFullScreenNotification,
        NSWindowDidChangeScreenProfileNotification
    };
    for (NSNotificationName name : names) {
        post(pass, window, name);
        observeWindow(rig, pass, ++step);
        if (pass.failure)
            return;
    }
    post(pass, window, NSWindowDidChangeBackingPropertiesNotification, @{ NSBackingPropertyOldScaleFactorKey: @1.0 });
    observeWindow(rig, pass, ++step);

    // Real changes of the window's state.
    timed(pass, [&] { [window resignKeyWindow]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [window orderOut:nil]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [window makeKeyAndOrderFront:nil]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [window miniaturize:nil]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [window deminiaturize:nil]; });
    observeWindow(rig, pass, ++step);
    if (pass.failure)
        return;

    // Out of the window and back, and to another window and back, with the changes deferred and not.
    RetainPtr other = adoptNS([[NSWindow alloc] initWithContentRect:NSMakeRect(0, 0, 800, 600) styleMask:NSWindowStyleMaskBorderless backing:NSBackingStoreBuffered defer:NO]);
    [other setReleasedWhenClosed:NO];
    timed(pass, [&] { [view removeFromSuperview]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [container addSubview:view]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [[other contentView] addSubview:view]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [other makeKeyAndOrderFront:nil]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [container addSubview:view]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [window makeKeyAndOrderFront:nil]; });
    observeWindow(rig, pass, ++step);
    if (pass.failure)
        return;

    // Deferred: the move out and in, and a move to the other window, then the end (asynchronous, then synchronous).
    timed(pass, [&] {
        [view _beginDeferringViewInWindowChanges];
        [view removeFromSuperview];
        [container addSubview:view];
        [view _endDeferringViewInWindowChanges];
    });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] {
        [view _beginDeferringViewInWindowChanges];
        [[other contentView] addSubview:view];
        [container addSubview:view];
        [view _endDeferringViewInWindowChangesSync];
    });
    observeWindow(rig, pass, ++step);

    // Prepared for a move: the web process is asked first, then the view moves to that window.
    __block bool prepared = false;
    {
        Timed timing(pass);
        [view _prepareForMoveToWindow:other.get() completionHandler:^{
            prepared = true;
        }];
        Util::runFor(&prepared, stepTimeout);
    }
    pass.checksum.hash(prepared);
    timed(pass, [&] { [[other contentView] addSubview:view]; });
    observeWindow(rig, pass, ++step);
    timed(pass, [&] { [container addSubview:view]; });
    observeWindow(rig, pass, ++step);

    timed(pass, [&] { [other close]; });
    timed(pass, [&] { [window makeKeyAndOrderFront:nil]; });
    observeWindow(rig, pass, ++step);
}

// ---- The driver ----

static void runShape(ShapeFunction shape, ASCIILiteral name, uint64_t recorded, unsigned timedPasses, RigKind kind = RigKind::Plain)
{
    Rig rig;
    if (!rig.setUp(kind)) {
        ADD_FAILURE() << "the page did not load";
        return;
    }

    Pass first;
    shape(rig, first);
    if (first.failure) {
        ADD_FAILURE() << first.failure << " after " << first.steps << " steps";
        return;
    }
    if (!first.signals) {
        ADD_FAILURE() << name.characters() << ": the page never reacted, so the shape did not reach the view";
        return;
    }
    bool benchmarking = getenv("WEBKIT_RUN_BENCHMARKS");
    if (!benchmarking) {
        SAFE_PRINTF("%s: checksum=%016llx\n", name, static_cast<unsigned long long>(first.checksum.value));
        EXPECT_EQ(first.checksum.value, recorded) << name.characters() << " recorded value is " << std::hex << first.checksum.value;
        return;
    }

    uint64_t steps = 0;
    Seconds viewTime { 0_s };
    for (unsigned i = 0; i < timedPasses; ++i) {
        // Each pass drains its own autoreleased objects, so memory stays flat over the passes.
        @autoreleasepool {
            Pass pass;
            shape(rig, pass);
            if (pass.failure) {
                ADD_FAILURE() << pass.failure;
                return;
            }
            steps += pass.steps;
            viewTime += pass.viewTime;
        }
    }
    double milliseconds = viewTime.milliseconds();
    SAFE_PRINTF("%s: %.1f ms %.2f MB/s checksum=%016llx\n", name, milliseconds, steps / milliseconds, static_cast<unsigned long long>(first.checksum.value));
    EXPECT_EQ(first.checksum.value, recorded) << name.characters() << " recorded value is " << std::hex << first.checksum.value;
}

} // namespace WKWebViewMacBench

TEST(WKWebViewMacBench, MouseMoveStream)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::mouseMoveShape, "MouseMoveStream"_s, WKWebViewMacBench::recordedMouseMoveStream, WKWebViewMacBench::timedPassesMouseMoveStream);
}

TEST(WKWebViewMacBench, MouseClickSequence)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::mouseClickShape, "MouseClickSequence"_s, WKWebViewMacBench::recordedMouseClickSequence, WKWebViewMacBench::timedPassesMouseClickSequence);
}

TEST(WKWebViewMacBench, ScrollWheelStream)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::scrollWheelShape, "ScrollWheelStream"_s, WKWebViewMacBench::recordedScrollWheelStream, WKWebViewMacBench::timedPassesScrollWheelStream);
}

TEST(WKWebViewMacBench, ScrollWheelSwipe)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::scrollWheelSwipeShape, "ScrollWheelSwipe"_s, WKWebViewMacBench::recordedScrollWheelSwipe, WKWebViewMacBench::timedPassesScrollWheelSwipe);
}

TEST(WKWebViewMacBench, KeyDownTyping)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::typingScript, "KeyDownTyping"_s, WKWebViewMacBench::recordedKeyDownTyping, WKWebViewMacBench::timedPassesKeyDownTyping);
}

TEST(WKWebViewMacBench, KeyEquivalent)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::keyEquivalentShape, "KeyEquivalent"_s, WKWebViewMacBench::recordedKeyEquivalent, WKWebViewMacBench::timedPassesKeyEquivalent);
}

TEST(WKWebViewMacBench, TextInputQueries)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::textInputShape, "TextInputQueries"_s, WKWebViewMacBench::recordedTextInputQueries, WKWebViewMacBench::timedPassesTextInputQueries);
}

TEST(WKWebViewMacBench, ResizeLoop)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::resizeShape, "ResizeLoop"_s, WKWebViewMacBench::recordedResizeLoop, WKWebViewMacBench::timedPassesResizeLoop);
}

TEST(WKWebViewMacBench, SelectionChange)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::selectionShape, "SelectionChange"_s, WKWebViewMacBench::recordedSelectionChange, WKWebViewMacBench::timedPassesSelectionChange);
}

TEST(WKWebViewMacBench, ValidateUserInterfaceItemSweep)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::validateShape, "ValidateUserInterfaceItemSweep"_s, WKWebViewMacBench::recordedValidateUserInterfaceItemSweep, WKWebViewMacBench::timedPassesValidateUserInterfaceItemSweep);
}

TEST(WKWebViewMacBench, IgnoredEvents)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::ignoredShape, "IgnoredEvents"_s, WKWebViewMacBench::recordedIgnoredEvents, WKWebViewMacBench::timedPassesIgnoredEvents);
}

TEST(WKWebViewMacBench, CorrectOrderInputMethod)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::correctOrderShape, "CorrectOrderInputMethod"_s, WKWebViewMacBench::recordedCorrectOrderInputMethod, WKWebViewMacBench::timedPassesCorrectOrderInputMethod, WKWebViewMacBench::RigKind::CorrectOrder);
}

TEST(WKWebViewMacBench, DragPromisedFiles)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::dragShape, "DragPromisedFiles"_s, WKWebViewMacBench::recordedDragPromisedFiles, WKWebViewMacBench::timedPassesDragPromisedFiles, WKWebViewMacBench::RigKind::Drag);
}

TEST(WKWebViewMacBench, WindowChanges)
{
    WKWebViewMacBench::runShape(WKWebViewMacBench::windowChangesShape, "WindowChanges"_s, WKWebViewMacBench::recordedWindowChanges, WKWebViewMacBench::timedPassesWindowChanges);
}

// The window changes with each pass in its own drained autorelease pool, as the timed passes run them, outside
// benchmark mode: a window the view releases once too often is freed before the pool's pop releases it.
TEST(WKWebViewMacBench, WindowChangesInAutoreleasePool)
{
    WKWebViewMacBench::Rig rig;
    if (!rig.setUp()) {
        ADD_FAILURE() << "the page did not load";
        return;
    }
    for (unsigned i = 0; i < 2; ++i) {
        @autoreleasepool {
            WKWebViewMacBench::Pass pass;
            WKWebViewMacBench::windowChangesShape(rig, pass);
            EXPECT_FALSE(pass.failure) << pass.failure;
        }
    }
}

// A process that only starts and exits: the cost a timed run of a shape subtracts.
TEST(WKWebViewMacBench, StartUp)
{
}

} // namespace TestWebKitAPI

#endif // PLATFORM(MAC)
