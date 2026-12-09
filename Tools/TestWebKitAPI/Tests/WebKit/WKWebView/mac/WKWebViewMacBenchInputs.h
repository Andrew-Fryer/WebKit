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

#pragma once

// The scripted event, query and validation streams and the driver for WKWebViewMacBench.mm.
//
// The driver names no implementation of the Mac view layer. It calls what AppKit calls on a real WKWebView in a
// window: the responder methods (mouseMoved:, mouseDown:, scrollWheel:, keyDown:, keyUp:, flagsChanged:,
// performKeyEquivalent:, the editing selectors), NSTextInputClient and its asynchronous form, validateUserInterfaceItem:,
// and setFrameSize:. The page logs what it receives (a fixed script, see pageMarkup), and the checksum holds that log,
// the answers of each call and what the view leaves visible on its own state (frame, layout mode, menu item states).
//
// What the checksum leaves out is what depends on time: the web process coalesces mouse moves and wheel events, so
// the page's counts of those are not hashed (the last position, the hovered element and the direction the page scrolled
// are); key, click and composition events are not coalesced, so their log is. Every wait is bounded (stepTimeout).

#if PLATFORM(MAC)

#import "Helpers/PlatformUtilities.h"
#import "Helpers/cocoa/TestWKWebView.h"
#if ENABLE(DRAG_SUPPORT)
#import "Helpers/cocoa/DragAndDropSimulator.h"
#endif
#import <AppKit/AppKit.h>
#import <WebKit/WKPreferencesPrivate.h>
#import <WebKit/WKWebViewPrivate.h>
#import <WebKit/WKWebViewPrivateForTesting.h>
#import <WebKit/_WKFeature.h>
#import <cmath>
#import <string>
#import <wtf/BlockPtr.h>
#import <wtf/MonotonicTime.h>
#import <wtf/RetainPtr.h>

// The asynchronous half of NSTextInputClient, declared locally and called on the web view.
@interface NSObject (WKWebViewMacBenchAsyncTextInput)
- (void)selectedRangeWithCompletionHandler:(void (^)(NSRange))completionHandler;
- (void)markedRangeWithCompletionHandler:(void (^)(NSRange))completionHandler;
- (void)hasMarkedTextWithCompletionHandler:(void (^)(BOOL))completionHandler;
- (void)isMarkedTextRequiredForCompositionWithCompletionHandler:(void (^)(BOOL))completionHandler;
- (void)attributedSubstringForProposedRange:(NSRange)range completionHandler:(void (^)(NSAttributedString *, NSRange))completionHandler;
- (void)firstRectForCharacterRange:(NSRange)range completionHandler:(void (^)(NSRect, NSRange))completionHandler;
- (void)characterIndexForPoint:(NSPoint)point completionHandler:(void (^)(NSUInteger))completionHandler;
- (void)unionRectForCharacterRange:(NSRange)range completionHandler:(void (^)(NSRect))completionHandler;
@end

// An item that is neither a menu item nor a toolbar item: validation answers it and leaves it alone.
@interface WMBItem : NSObject <NSValidatedUserInterfaceItem>
@property (nonatomic) SEL action;
@property (nonatomic) NSInteger tag;
@end
@implementation WMBItem
@end

// An input method that answers each key down from a script, on the main run loop after the event returns (as the
// system's does), so a key up sent at once finds the key down's reply still in flight.
@interface WMBInputAction : NSObject {
@public
    RetainPtr<NSString> markedText;
    RetainPtr<NSString> insertedText;
    NSRange selectedRange;
    NSRange replacementRange;
    BOOL handled;
}
@end
@implementation WMBInputAction
@end

@interface WMBInputContext : NSTextInputContext {
@public
    RetainPtr<NSMutableArray<WMBInputAction *>> actions;
    RetainPtr<NSMutableArray<NSString *>> eventLog;
    NSUInteger received; // every key down handed to the input method
    NSUInteger scripted; // those it had an action for
    NSUInteger completed; // those it has answered
}
@end
@implementation WMBInputContext

// An event the script has no action for: the input method does not handle it. A key down counts as answered once the
// reply has been given, so a wait for `completed` to reach `received` covers unscripted key downs as well.
- (void)declineLater:(void (^)(BOOL))completionHandler isKeyDown:(BOOL)isKeyDown
{
    RetainPtr<WMBInputContext> protectedSelf { self };
    auto completion = makeBlockPtr(completionHandler);
    dispatch_async(dispatch_get_main_queue(), ^{
        completion(NO);
        if (isKeyDown)
            ++protectedSelf->completed;
    });
}

- (void)handleEventByInputMethod:(NSEvent *)event completionHandler:(void (^)(BOOL))completionHandler
{
    if (event.type != NSEventTypeKeyDown) {
        [self declineLater:completionHandler isKeyDown:NO];
        return;
    }
    ++received;
    if (![actions count]) {
        [self declineLater:completionHandler isKeyDown:YES];
        return;
    }
    RetainPtr<WMBInputAction> action = [actions firstObject];
    [actions removeObjectAtIndex:0];
    ++scripted;
    RetainPtr<WMBInputContext> protectedSelf { self };
    auto completion = makeBlockPtr(completionHandler);
    dispatch_async(dispatch_get_main_queue(), ^{
        NSString *label = action->markedText ? action->markedText.get() : action->insertedText.get();
        [protectedSelf->eventLog addObject:[NSString stringWithFormat:@"%@%@", action->markedText ? @"m:" : @"i:", label]];
        if (action->markedText)
            [(id<NSTextInputClient>)protectedSelf.get().client setMarkedText:action->markedText.get() selectedRange:action->selectedRange replacementRange:action->replacementRange];
        else
            [(id<NSTextInputClient>)protectedSelf.get().client insertText:action->insertedText.get() replacementRange:action->replacementRange];
        completion(action->handled);
        ++protectedSelf->completed;
    });
}

@end

@interface WMBInputWebView : TestWKWebView {
    RetainPtr<WMBInputContext> _context;
}
- (WMBInputContext *)mockContext;
@end
@implementation WMBInputWebView

- (WMBInputContext *)mockContext
{
    if (!_context) {
        _context = adoptNS([[WMBInputContext alloc] initWithClient:(id<NSTextInputClient>)self]);
        _context.get()->actions = adoptNS([NSMutableArray new]);
        _context.get()->eventLog = adoptNS([NSMutableArray new]);
    }
    return _context.get();
}

- (NSTextInputContext *)inputContext
{
    return self.mockContext;
}

- (NSTextInputContext *)_web_superInputContext
{
    return self.mockContext;
}

@end

namespace TestWebKitAPI::WKWebViewMacBench {

static constexpr Seconds stepTimeout = 10_s;
static constexpr Seconds latchTimeout = 150_ms; // The scrolling tree's latch is 100 ms after a gesture's last event.

struct Fnv {
    uint64_t value { 14695981039346656037ull };

    void hash(uint64_t word)
    {
        for (unsigned i = 0; i < 8; ++i) {
            value ^= static_cast<uint8_t>(word >> (8 * i));
            value *= 1099511628211ull;
        }
    }
    void hashSigned(int64_t word) { hash(static_cast<uint64_t>(word)); }
    void hashDouble(double d) { hashSigned(static_cast<int64_t>(std::llround(d))); }
    void hashString(const char* s)
    {
        for (; s && *s; ++s) {
            value ^= static_cast<uint8_t>(*s);
            value *= 1099511628211ull;
        }
        value ^= 0xff;
        value *= 1099511628211ull;
    }
    void hashNSString(NSString *s) { hashString(s ? s.UTF8String : "(nil)"); }
    void hashRange(NSRange r)
    {
        hash(r.location == NSNotFound ? ~0ull : r.location);
        hash(r.length == NSNotFound ? ~0ull : r.length);
    }
    void hashRect(NSRect r)
    {
        hashDouble(r.origin.x);
        hashDouble(r.origin.y);
        hashDouble(r.size.width);
        hashDouble(r.size.height);
    }
};

class Lcg {
public:
    explicit Lcg(uint64_t seed)
        : m_state(seed * 6364136223846793005ull + 1442695040888963407ull)
    {
    }
    uint32_t next()
    {
        m_state = m_state * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<uint32_t>(m_state >> 33);
    }
    int range(int low, int high) { return low + static_cast<int>(next() % static_cast<uint32_t>(high - low + 1)); }

private:
    uint64_t m_state;
};

// What one pass leaves behind. `viewTime` counts only the time inside the calls under test (the shape says which; a
// call whose work completes in the web process includes the wait), not the observations that drain the page.
// `signals` counts the observable reactions of the page (a position that moved, a log that grew, a selection that
// changed): a shape whose first pass has none did not reach the view.
struct Pass {
    Fnv checksum;
    uint64_t steps { 0 };
    uint64_t signals { 0 };
    Seconds viewTime { 0_s };
    const char* failure { nullptr };

    void fail(const char* why)
    {
        if (!failure)
            failure = why;
    }
};

template<typename F> static void timed(Pass& pass, F&& call)
{
    auto start = MonotonicTime::now();
    call();
    pass.viewTime += MonotonicTime::now() - start;
    ++pass.steps;
}

// The same for a scope, where the calls use __block variables (a lambda cannot capture those).
struct Timed {
    explicit Timed(Pass& pass)
        : pass(pass)
        , start(MonotonicTime::now())
    {
    }
    ~Timed()
    {
        pass.viewTime += MonotonicTime::now() - start;
        ++pass.steps;
    }
    Pass& pass;
    MonotonicTime start;
};

// The page. `reset()` restores the content and the focus; `dump()` returns and clears the log with the page's state;
// `sel()` the selection. The mouse-move and wheel listeners record the last event only (see the header comment).
static NSString *const pageMarkup = @""
    "<style>"
    "body { margin: 0; height: 3000px; font: 16px Menlo, monospace; }"
    "#ed { position: absolute; left: 20px; top: 20px; width: 520px; height: 120px; border: 1px solid #888; overflow: auto; }"
    "#fld { position: absolute; left: 20px; top: 160px; width: 300px; }"
    ".box { position: absolute; top: 220px; width: 100px; height: 60px; }"
    "#a { left: 20px; background: #fdd; } #b { left: 140px; background: #dfd; } #c { left: 260px; background: #ddf; }"
    "</style>"
    "<div id='ed' contenteditable></div><input id='fld' value='field text'>"
    "<div id='a' class='box'>a</div><div id='b' class='box'>b</div><div id='c' class='box'>c</div>"
    "<script>"
    "const ed = document.getElementById('ed'), fld = document.getElementById('fld');"
    "const TEXT = '<p>The quick brown fox jumps over the lazy dog.</p><p>Pack my box with five dozen liquor jugs.</p><p>Sphinx of black quartz, judge my vow.</p>';"
    "var L = [], last = { x: -1, y: -1, m: 0 }, hover = '', sentinel = 0;"
    "function lg(s) { L.push(s); }"
    "function mods(e) { return (e.shiftKey ? 's' : '') + (e.ctrlKey ? 'c' : '') + (e.altKey ? 'a' : '') + (e.metaKey ? 'm' : ''); }"
    "function target(e) { return e.target.id || e.target.nodeName; }"
    "document.addEventListener('keydown', e => lg('kd:' + e.key + ':' + e.code + ':' + e.keyCode + ':' + mods(e) + (e.repeat ? 'r' : '')));"
    "document.addEventListener('keypress', e => lg('kp:' + e.key + ':' + e.charCode + ':' + mods(e)));"
    "document.addEventListener('keyup', e => { if (e.ctrlKey && e.altKey && e.shiftKey && e.key.toLowerCase() == 'z') sentinel++; else lg('ku:' + e.key + ':' + e.code + ':' + mods(e)); });"
    "document.addEventListener('beforeinput', e => lg('bi:' + e.inputType + ':' + e.data));"
    "document.addEventListener('input', e => lg('in:' + e.inputType + ':' + e.data));"
    "document.addEventListener('compositionstart', e => lg('cs'));"
    "document.addEventListener('compositionupdate', e => lg('cu:' + e.data));"
    "document.addEventListener('compositionend', e => lg('ce:' + e.data));"
    "document.addEventListener('mousedown', e => lg('md:' + target(e) + ':' + e.button + ':' + e.detail + ':' + mods(e)));"
    "document.addEventListener('mouseup', e => lg('mu:' + target(e) + ':' + e.button + ':' + e.detail + ':' + mods(e)));"
    "document.addEventListener('click', e => lg('ck:' + target(e) + ':' + e.detail + ':' + mods(e)));"
    "document.addEventListener('dblclick', e => lg('dc:' + target(e)));"
    "document.addEventListener('mousemove', e => { last = { x: e.clientX, y: e.clientY, m: (e.shiftKey ? 1 : 0) + (e.altKey ? 2 : 0) + (e.metaKey ? 4 : 0) }; });"
    "document.addEventListener('mouseover', e => { hover = target(e); });"
    "function reset() { ed.innerHTML = TEXT; fld.value = 'field text'; L.length = 0; last = { x: -1, y: -1, m: 0 }; hover = ''; sentinel = 0; ed.focus(); getSelection().collapse(ed.firstChild.firstChild, 0); window.scrollTo(0, 0); return 1; }"
    "function blurAll() { document.activeElement.blur(); getSelection().removeAllRanges(); return 1; }"
    "function setSel(a, b) { ed.focus(); const n = ed.firstChild.firstChild; getSelection().setBaseAndExtent(n, a, n, b); return 1; }"
    "function setSel2(a, b) { ed.focus(); const n = ed.lastChild.firstChild; getSelection().setBaseAndExtent(n, a, n, b); return 1; }"
    "function setFld(a, b) { fld.focus(); fld.setSelectionRange(a, b); return 1; }"
    "function sel() { const s = getSelection(); return [s.type, s.anchorNode && s.anchorNode.nodeName + s.anchorOffset, s.focusNode && s.focusNode.nodeName + s.focusOffset, String(s), document.activeElement.id, fld.selectionStart, fld.selectionEnd].join(':'); }"
    "function dump() { const s = L.join('|') + '#' + last.x + ',' + last.y + ',' + last.m + '#' + hover + '#' + ed.textContent + '#' + fld.value + '#' + sel(); L.length = 0; return s; }"
    "function pos() { return Math.round(window.scrollY) + ',' + Math.round(window.scrollX); }"
    "var W = [];"
    "document.addEventListener('visibilitychange', () => W.push('v:' + document.visibilityState));"
    "window.addEventListener('focus', () => W.push('f'));"
    "window.addEventListener('blur', () => W.push('b'));"
    "function wstate() { return document.visibilityState + ',' + document.hasFocus(); }"
    "function wdump() { const s = W.join('|') + '#' + wstate(); W.length = 0; return s; }"
    "</script>";

// The page's coordinates (the web view is flipped) as a point in the window.
static NSPoint inWindow(NSView *view, CGFloat x, CGFloat y)
{
    return [view convertPoint:NSMakePoint(x, y) toView:nil];
}

// nil when the script fails or does not complete within stepTimeout.
static RetainPtr<NSString> evaluate(TestWKWebView *webView, NSString *script)
{
    __block bool done = false;
    __block RetainPtr<NSString> result;
    [webView evaluateJavaScript:script completionHandler:^(id value, NSError *error) {
        if (!error && value)
            result = [NSString stringWithFormat:@"%@", value];
        done = true;
    }];
    if (!Util::runFor(&done, stepTimeout))
        return nil;
    return result;
}

static bool presentationUpdate(TestWKWebView *webView)
{
    __block bool done = false;
    [webView _doAfterNextPresentationUpdate:^{
        done = true;
    }];
    return Util::runFor(&done, stepTimeout);
}

static bool drainMouse(TestWKWebView *webView)
{
    __block bool done = false;
    [webView _doAfterProcessingAllPendingMouseEvents:^{
        done = true;
    }];
    return Util::runFor(&done, stepTimeout);
}

// A round trip to the web process, then the presentation update that carries the editor state it sent meanwhile.
static bool drain(TestWKWebView *webView)
{
    return evaluate(webView, @"1") && presentationUpdate(webView) && evaluate(webView, @"1");
}

// ---- Events ----

static NSEvent *keyEvent(TestWKWebView *view, NSEventType type, NSString *characters, NSString *plain, unsigned short code, NSEventModifierFlags flags)
{
    return [NSEvent keyEventWithType:type location:NSZeroPoint modifierFlags:flags timestamp:view.eventTimestamp windowNumber:view.window.windowNumber context:nil characters:characters charactersIgnoringModifiers:plain isARepeat:NO keyCode:code];
}

static NSString *functionKey(unichar key) { return [NSString stringWithCharacters:&key length:1]; }

struct Key {
    NSString *characters;
    NSString *plain;
    unsigned short code;
    NSEventModifierFlags flags;
};

static Key letterKey(Lcg& random, NSEventModifierFlags flags)
{
    // ANSI key codes of the letters a..z.
    static constexpr unsigned short codes[26] = { 0, 11, 8, 2, 14, 3, 5, 4, 34, 38, 40, 37, 46, 45, 31, 35, 12, 15, 1, 17, 32, 9, 13, 7, 16, 6 };
    unsigned index = random.range(0, 25);
    unichar plain = 'a' + index;
    unichar shifted = (flags & NSEventModifierFlagShift) ? 'A' + index : plain;
    return { [NSString stringWithCharacters:&shifted length:1], [NSString stringWithCharacters:&plain length:1], codes[index], flags };
}

// Left, right, down, up, delete, forward delete, home, end, return, tab, space, escape.
static Key namedKey(unsigned which, NSEventModifierFlags flags)
{
    constexpr NSEventModifierFlags fn = NSEventModifierFlagFunction | NSEventModifierFlagNumericPad;
    switch (which % 12) {
    case 0: return { functionKey(NSLeftArrowFunctionKey), functionKey(NSLeftArrowFunctionKey), 123, flags | fn };
    case 1: return { functionKey(NSRightArrowFunctionKey), functionKey(NSRightArrowFunctionKey), 124, flags | fn };
    case 2: return { functionKey(NSDownArrowFunctionKey), functionKey(NSDownArrowFunctionKey), 125, flags | fn };
    case 3: return { functionKey(NSUpArrowFunctionKey), functionKey(NSUpArrowFunctionKey), 126, flags | fn };
    case 4: return { @"\x7f", @"\x7f", 51, flags };
    case 5: return { functionKey(NSDeleteFunctionKey), functionKey(NSDeleteFunctionKey), 117, flags | NSEventModifierFlagFunction };
    case 6: return { functionKey(NSHomeFunctionKey), functionKey(NSHomeFunctionKey), 115, flags | NSEventModifierFlagFunction };
    case 7: return { functionKey(NSEndFunctionKey), functionKey(NSEndFunctionKey), 119, flags | NSEventModifierFlagFunction };
    case 8: return { @"\r", @"\r", 36, flags };
    case 9: return { @"\t", @"\t", 48, flags };
    case 10: return { @" ", @" ", 49, flags };
    default: return { @"\x1b", @"\x1b", 53, flags };
    }
}

static void keyDownUp(TestWKWebView *view, Pass& pass, const Key& key, bool sendUp = true)
{
    timed(pass, [&] {
        [view keyDown:keyEvent(view, NSEventTypeKeyDown, key.characters, key.plain, key.code, key.flags)];
    });
    if (sendUp) {
        timed(pass, [&] {
            [view keyUp:keyEvent(view, NSEventTypeKeyUp, key.characters, key.plain, key.code, key.flags)];
        });
    }
}

// A key up of Ctrl-Option-Shift-Z, which the page counts and does not log: its arrival means every earlier key event
// was handled (key events are sent one at a time, in order).
static void sendSentinel(TestWKWebView *view, Pass& pass, unsigned& sent)
{
    ++sent;
    Key key { @"z", @"z", 6, NSEventModifierFlagControl | NSEventModifierFlagOption | NSEventModifierFlagShift };
    [view keyUp:keyEvent(view, NSEventTypeKeyUp, key.characters, key.plain, key.code, key.flags)];
}

static bool waitSentinel(TestWKWebView *view, unsigned sent)
{
    for (unsigned attempt = 0; attempt < 400; ++attempt) {
        RetainPtr count = evaluate(view, @"sentinel");
        if (!count)
            return false;
        if (count.get().integerValue >= static_cast<NSInteger>(sent))
            return true;
        Util::runFor(5_ms);
    }
    return false;
}

static NSInteger gEventNumber = 0;

static NSEvent *mouseEvent(TestWKWebView *view, NSEventType type, CGFloat x, CGFloat y, NSEventModifierFlags flags, NSInteger clickCount)
{
    NSPoint location = inWindow(view, x, y);
    NSInteger windowNumber = view.window.windowNumber;
    if (type == NSEventTypeMouseEntered || type == NSEventTypeMouseExited)
        return [NSEvent enterExitEventWithType:type location:location modifierFlags:flags timestamp:view.eventTimestamp windowNumber:windowNumber context:nil eventNumber:++gEventNumber trackingNumber:1 userData:nil];
    return [NSEvent mouseEventWithType:type location:location modifierFlags:flags timestamp:view.eventTimestamp windowNumber:windowNumber context:nil eventNumber:++gEventNumber clickCount:clickCount pressure:type == NSEventTypeLeftMouseUp ? 0 : 1];
}

// ---- The rig ----

// Plain: the page above in a TestWKWebView. CorrectOrder: the same page in a view whose input context is the scripted
// input method, with the preference that makes key events follow the input method's reply. Drag: the drag page in the
// web view of a DragAndDropSimulator.
enum class RigKind { Plain, CorrectOrder, Drag };

// Two files with fixed names and contents, for the drags that promise files.
static RetainPtr<NSArray<NSURL *>> promisedFileURLs()
{
    NSURL *directory = [NSURL fileURLWithPath:[NSTemporaryDirectory() stringByAppendingPathComponent:@"WKWebViewMacBench"] isDirectory:YES];
    [[NSFileManager defaultManager] createDirectoryAtURL:directory withIntermediateDirectories:YES attributes:nil error:nil];
    RetainPtr urls = adoptNS([NSMutableArray new]);
    NSArray *names = @[ @"promised-one.txt", @"promised-two.html" ];
    NSArray *contents = @[ @"first promised file", @"<html><body>second promised file</body></html>" ];
    for (NSUInteger i = 0; i < names.count; ++i) {
        NSURL *url = [directory URLByAppendingPathComponent:names[i]];
        [contents[i] writeToURL:url atomically:YES encoding:NSUTF8StringEncoding error:nil];
        [urls addObject:url];
    }
    return urls;
}

// The drag page: a draggable image, a paragraph of text, a link and a drop zone. The document's dragover handler
// accepts a drop over #drop and refuses it elsewhere, so a drag that ends outside takes the exit path. The page logs
// what the drag delivered: dragstart, dragenter, dragleave, dragend and drop (the types and, for files, name:size).
// Dragover is not logged: the web process fires it on a timer.
static NSString *const dragMarkup = @""
    "<style>"
    "body { margin: 0; font: 16px Menlo, monospace; }"
    "#img { position: absolute; left: 20px; top: 20px; width: 80px; height: 80px; }"
    "#txt { position: absolute; left: 120px; top: 20px; margin: 0; width: 200px; }"
    "#lnk { position: absolute; left: 340px; top: 20px; }"
    "#drop { position: absolute; left: 20px; top: 200px; width: 300px; height: 150px; border: 1px solid #888; }"
    "</style>"
    "<img id='img' src='data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mP8z8BQDwAEhQGAhKmMIQAAAABJRU5ErkJggg=='>"
    "<p id='txt'>Draggable paragraph of text</p><a id='lnk' href='https://example.com/linked'>example link</a><div id='drop'></div>"
    "<script>"
    "var L = [];"
    "function lg(s) { L.push(s); }"
    "function types(e) { return Array.from(e.dataTransfer.types).sort().join(','); }"
    "function files(e) { return Array.from(e.dataTransfer.files).map(f => f.name + ':' + f.size).sort().join(';'); }"
    "document.addEventListener('dragstart', e => lg('ds:' + (e.target.id || e.target.nodeName)));"
    "document.addEventListener('dragenter', e => { e.preventDefault(); lg('de:' + (e.target.id || e.target.nodeName)); });"
    "document.addEventListener('dragover', e => { e.preventDefault(); e.dataTransfer.dropEffect = e.target.id == 'drop' ? 'copy' : 'none'; });"
    "document.addEventListener('dragleave', e => lg('dl:' + (e.target.id || e.target.nodeName)));"
    "document.addEventListener('dragend', e => lg('dn:' + e.dataTransfer.dropEffect));"
    "document.addEventListener('drop', e => { e.preventDefault(); lg('dr:' + types(e) + '#' + files(e) + '#' + e.dataTransfer.getData('text/plain') + '#' + e.dataTransfer.getData('text/uri-list')); });"
    "function reset() { L.length = 0; getSelection().removeAllRanges(); return 1; }"
    "function selectText() { getSelection().selectAllChildren(document.getElementById('txt')); return 1; }"
    "function dump() { const s = L.join('|'); L.length = 0; return s; }"
    "</script>";

class Rig {
public:
    RetainPtr<TestWKWebView> webView;
    unsigned sentinels { 0 };
    RigKind kind { RigKind::Plain };
#if ENABLE(DRAG_SUPPORT)
    RetainPtr<DragAndDropSimulator> simulator;
#endif

    bool setUp(RigKind rigKind = RigKind::Plain)
    {
        kind = rigKind;
        if (kind == RigKind::CorrectOrder) {
            RetainPtr configuration = adoptNS([[WKWebViewConfiguration alloc] init]);
            for (_WKFeature *feature in [WKPreferences _features]) {
                if ([feature.key isEqualToString:@"InputMethodUsesCorrectKeyEventOrder"])
                    [[configuration preferences] _setEnabled:YES forFeature:feature];
            }
            webView = adoptNS([[WMBInputWebView alloc] initWithFrame:NSMakeRect(0, 0, 800, 600) configuration:configuration.get()]);
        } else if (kind == RigKind::Drag) {
#if ENABLE(DRAG_SUPPORT)
            simulator = adoptNS([[DragAndDropSimulator alloc] initWithWebViewFrame:NSMakeRect(0, 0, 800, 600)]);
            webView = [simulator webView];
#else
            return false;
#endif
        } else
            webView = adoptNS([[TestWKWebView alloc] initWithFrame:NSMakeRect(0, 0, 800, 600)]);
        if (kind != RigKind::Drag)
            [[webView window] setIgnoresMouseEvents:YES]; // the real pointer must not reach the page
        [webView loadHTMLString:kind == RigKind::Drag ? dragMarkup : pageMarkup baseURL:nil];
        bool loaded = Util::waitFor([&] {
            RetainPtr state = evaluate(webView.get(), @"document.readyState == 'complete' && typeof dump == 'function'");
            return [state isEqualToString:@"1"];
        });
        if (!loaded || !presentationUpdate(webView.get()))
            return false;
        [webView focus];
        return resetPage();
    }

    // Content restored, the caret at the start of the editable's first paragraph, focus in the editable.
    bool resetPage()
    {
        if (!evaluate(webView.get(), @"reset()") || !drain(webView.get()))
            return false;
        [webView focus];
        return true;
    }

    // Hashes the page's log and state. Returns the dump.
    RetainPtr<NSString> hashPageState(Pass& pass)
    {
        RetainPtr state = evaluate(webView.get(), @"dump()");
        if (!state) {
            pass.fail("reading the page's state did not complete within stepTimeout");
            return nil;
        }
        pass.checksum.hashNSString(state.get());
        return state;
    }

    // The value of `script` once it holds across two rendering updates (visibility and focus follow the window with
    // a delay). Hashes it.
    RetainPtr<NSString> settledValue(Pass& pass, NSString *script)
    {
        RetainPtr<NSString> previous;
        for (unsigned attempt = 0; attempt < 200; ++attempt) {
            if (!presentationUpdate(webView.get())) {
                pass.fail("no presentation update within stepTimeout");
                return nil;
            }
            RetainPtr current = evaluate(webView.get(), script);
            if (!current) {
                pass.fail("reading the page's value did not complete within stepTimeout");
                return nil;
            }
            if (previous && [current isEqualToString:previous.get()]) {
                pass.checksum.hashNSString(current.get());
                return current;
            }
            previous = current;
        }
        pass.fail("the page's value did not settle");
        return nil;
    }

    // The root scroller's position once it holds across two rendering updates and the latch timeout.
    RetainPtr<NSString> settledPosition(Pass& pass)
    {
        RetainPtr<NSString> previous;
        for (unsigned attempt = 0; attempt < 200; ++attempt) {
            if (!presentationUpdate(webView.get())) {
                pass.fail("no presentation update within stepTimeout");
                return nil;
            }
            RetainPtr current = evaluate(webView.get(), @"pos()");
            if (!current) {
                pass.fail("reading the scroll position did not complete within stepTimeout");
                return nil;
            }
            bool settled = previous && [current isEqualToString:previous.get()];
            previous = current;
            if (!settled)
                continue;
            Util::runFor(latchTimeout);
            RetainPtr confirmed = evaluate(webView.get(), @"pos()");
            if (confirmed && [confirmed isEqualToString:previous.get()])
                return confirmed;
            previous = confirmed;
        }
        pass.fail("the scroll position did not settle");
        return nil;
    }
};

} // namespace TestWebKitAPI::WKWebViewMacBench

#endif // PLATFORM(MAC)
