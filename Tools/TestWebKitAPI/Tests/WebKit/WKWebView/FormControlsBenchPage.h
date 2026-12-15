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

// The page FormControlsBench loads. `bench.setup(name)` builds the shape's document (deterministic: a fixed
// generator, no random or time input) and returns { ok, bytes }, the markup's length. `bench.run(name, pass, wantDigest)`
// does one pass and returns { ms, bytes, checksum }: `ms` is the time of the work the shape measures, in the web
// process (style resolution, layout, scrolling or colour resolution); building the inputs and hashing what the
// page then reads are outside it. `checksum` is a 64-bit digest as 16 hex digits of the computed styles and
// geometry the page reads after the pass, when `wantDigest` is true and an empty string otherwise.
//
// A paint shape's pass changes the controls' states (outside the time), then takes `internals.snapshotNode` of each
// group of controls (or, for the list box, of the list at eight scroll positions): the web process paints the node
// into an image buffer (`WebCore::snapshotNode`: the same box painters, `RenderTheme` and `ControlPart::draw` the page's
// own paint calls) and `ms` is that call's time in the web process, with no compositing and no UI process. On Cocoa the
// buffer is remote: the drawing runs in the GPU process and the call waits for it. It includes the image buffer's
// allocation and the pixel read-back `internals` makes, so the pass times the same number of snapshots of a blank node of
// the same size, and returns that as `baselineMs`: a floor of what is not the controls. A paint shape's metric is the
// run's summed `ms` less its summed `baselineMs`.
// The checksum of a paint shape is the pixels of pass 0's snapshots. The shape needs `window.internals`, which the
// test's process pool injects (`InternalsInjectedBundleTest`).

namespace TestWebKitAPI::FormControlsBenchInputs {

static constexpr auto pageScript = R"BENCH(
const bench = (() => {

class Hash {
    constructor() { this.a = 0x811c9dc5; this.b = 0x9747b28c; }
    byte(x) { this.a = Math.imul(this.a ^ x, 16777619) >>> 0; this.b = (Math.imul(this.b, 31) + x + 1) >>> 0; }
    word(w) { this.byte(w & 255); this.byte((w >>> 8) & 255); this.byte((w >>> 16) & 255); this.byte(w >>> 24); }
    num(n) { this.word(n >>> 0); this.word(Math.floor(n / 4294967296) >>> 0); }
    str(s) {
        s = String(s);
        this.num(s.length);
        for (let i = 0; i < s.length; ++i) { const c = s.charCodeAt(i); this.byte(c & 255); this.byte(c >>> 8); }
    }
    hex() { return this.a.toString(16).padStart(8, '0') + this.b.toString(16).padStart(8, '0'); }
}

const words = ['alpha', 'beta', 'gamma', 'delta', 'epsilon', 'zeta', 'eta', 'theta', 'iota', 'kappa', 'lambda', 'mu', 'nu'];
const label = (k, long) => 'Item ' + words[k % words.length] + (long && k % 3 == 0 ? ' ' + words[(k * 5 + 1) % words.length] + ' ' + k : '');
const rootElement = () => document.getElementById('root');
const flushStyle = () => getComputedStyle(rootElement()).getPropertyValue('color');
const flushLayout = () => rootElement().offsetHeight;
const timed = (fn) => { const start = performance.now(); fn(); return performance.now() - start; };

const options = (i, n, long) => {
    let html = '';
    for (let j = 0; j < n; ++j)
        html += `<option${(i + j) % 5 == 0 ? ' selected' : ''}${(i + j) % 9 == 4 ? ' disabled' : ''}>${label(i * 7 + j, long)}</option>`;
    return html;
};

// The twenty kinds of control a mixed page holds, in the states the theme distinguishes.
const controlHTML = (kind, i) => {
    const disabled = i % 7 == 3 ? ' disabled' : '';
    const readonly = i % 11 == 5 ? ' readonly' : '';
    const checked = i % 3 == 0 ? ' checked' : '';
    switch (kind % 20) {
    case 0: return `<input type=checkbox${checked}${disabled}>`;
    case 1: return `<input type=radio name=g${i % 50}${checked}${disabled}>`;
    case 2: return `<input type=checkbox switch${checked}${disabled}>`;
    case 3: return `<button${disabled}>${label(i)}</button>`;
    case 4: return `<input type=submit value="${label(i)}"${disabled}>`;
    case 5: return `<select${disabled}>${options(i, 3, true)}</select>`;
    case 6: return `<select size=3${disabled}>${options(i, 6, false)}</select>`;
    case 7: return `<input type=text value="${label(i)}"${readonly}${disabled}>`;
    case 8: return `<input type=search value="${label(i)}" results=5${readonly}${disabled}>`;
    case 9: return `<input type=password value="secret${i}"${readonly}${disabled}>`;
    case 10: return `<input type=number value=${i % 100} min=0 max=99${readonly}${disabled}>`;
    case 11: return `<textarea rows=2 cols=10${readonly}${disabled}>${label(i)}</textarea>`;
    case 12: return `<input type=range min=0 max=100 step=${1 + i % 5} value=${i % 101} list=ticks${disabled}>`;
    case 13: return `<progress max=100 value=${i % 101}></progress>`;
    case 14: return `<meter min=0 max=100 low=25 high=75 optimum=${i % 3 * 50} value=${i % 101}></meter>`;
    case 15: return `<input type=color value="#${(0x102030 + i * 4093 & 0xffffff).toString(16).padStart(6, '0')}"${disabled}>`;
    case 16: return `<input type=file${i % 2 ? ' multiple' : ''}${disabled}>`;
    case 17: return `<input type=date value="2026-0${1 + i % 9}-1${i % 9}"${readonly}${disabled}>`;
    case 18: return `<input type=button value="${label(i)}"${disabled}>`;
    default: return `<button class=a${i % 4}${disabled}>Go</button>`;
    }
};

const mixed = (count) => {
    let html = '<datalist id=ticks><option value=0><option value=25><option value=50><option value=100></datalist>';
    for (let i = 0; i < count; ++i)
        html += `<div class=cell>${controlHTML(i % 20, i)}</div>`;
    return html;
};

const textFields = (count) => {
    let html = '';
    for (let i = 0; i < count; ++i) {
        const style = `font-size:${11 + i % 8}px;padding:${i % 4}px`;
        switch (i % 5) {
        case 0: html += `<div><input type=text size=${8 + i % 20} value="${label(i, true)}" style="${style}"></div>`; break;
        case 1: html += `<div><input type=search size=${8 + i % 20} placeholder="${label(i)}" results=5 style="${style}"></div>`; break;
        case 2: html += `<div><input type=text value="${label(i)}" style="${style};width:${40 + i % 5 * 10}%"></div>`; break;
        case 3: html += `<div><input type=search value="${label(i, true)}" style="${style};width:${30 + i % 6 * 10}%"></div>`; break;
        default: html += `<div><input type=text placeholder="${label(i)}" maxlength=${5 + i % 30} style="${style}"${i % 10 == 4 ? ' disabled' : ''}></div>`; break;
        }
    }
    return html;
};

// A paint shape's controls in groups of 100 cells (10 rows of 10), each group one snapshot of 1,000 by 300 points, and a
// blank node of the same size for the baseline.
const grouped = (count) => {
    let html = '<datalist id=ticks><option value=0><option value=25><option value=50><option value=100></datalist>';
    for (let i = 0; i < count; ++i) {
        if (i % 100 == 0)
            html += `${i ? '</div>' : ''}<div class=grp>`;
        html += `<div class=cell>${controlHTML(i % 20, i)}</div>`;
    }
    return html + '</div><div class=blank></div>';
};
const groupCSS = '.grp,.blank{width:1000px;height:300px;overflow:hidden}';

// The six parts that draw with CoreUI alone and never an NSCell, for the shapes with the setting off: progress, inner spin
// button, slider track, switch, menu-list button and text area. A number input's field and a range's thumb are cells, so
// their appearance is removed and only the spin button and the track remain.
const partHTML = (i) => {
    const disabled = i % 7 == 3 ? ' disabled' : '';
    switch (i % 6) {
    case 0: return `<progress max=100 value=${i % 101}></progress>`;
    case 1: return `<input type=number value=${i % 100} min=0 max=99${disabled}>`;
    case 2: return `<input type=range min=0 max=100 step=${1 + i % 5} value=${i % 101}${disabled}>`;
    case 3: return `<input type=checkbox switch${i % 3 == 0 ? ' checked' : ''}${disabled}>`;
    case 4: return `<select style="-webkit-appearance:menulist-button"${disabled}>${options(i, 3, true)}</select>`;
    default: return `<textarea rows=2 cols=10${disabled}>${label(i)}</textarea>`;
    }
};
const partsCSS = 'input[type=number]{-webkit-appearance:none}input[type=number]::-webkit-inner-spin-button{opacity:1}'
    + 'input[type=range]::-webkit-slider-thumb{-webkit-appearance:none}';
const groupedParts = (count) => {
    let html = '';
    for (let i = 0; i < count; ++i) {
        if (i % 100 == 0)
            html += `${i ? '</div>' : ''}<div class=grp>`;
        html += `<div class=cell>${partHTML(i)}</div>`;
    }
    return html + '</div><div class=blank></div>';
};

const repeat = (count, make) => { let html = ''; for (let i = 0; i < count; ++i) html += make(i); return html; };

const baseCSS = 'html,body{margin:0}.cell{display:inline-block;width:100px;height:30px;overflow:hidden;vertical-align:top}'
    + '.cell>*{max-width:96px;box-sizing:border-box}'
    + '.a0{-webkit-appearance:square-button}.a1{-webkit-appearance:default-button}.a2{-webkit-appearance:menulist-button}.a3{-webkit-appearance:push-button}';
const fontVariants = ['f0', 'f1', 'f2'];
const fontCSS = '.f0{font-size:13px}.f1{font-size:16px}.f2{font-size:11px}#root.f0 .cell>*,#root.f1 .cell>*,#root.f2 .cell>*{font-size:inherit}';
const widthVariants = ['w0', 'w1', 'w2'];
const widthCSS = '.w0{width:900px}.w1{width:600px}.w2{width:333px}';

// Each shape: the markup, its style sheet, the action a pass takes and the classes of the root it cycles through.
const specs = {
    StyleAdjust: { html: () => mixed(2000), css: fontCSS, action: 'style', variants: fontVariants, reps: 2 },
    StyleAdjustControlParts: { html: () => mixed(2000), css: fontCSS, action: 'style', variants: fontVariants, reps: 2 },
    // Author borders and backgrounds make a control fall back to its base appearance; appearance: none removes it.
    StyleAdjustAuthorStyled: {
        html: () => mixed(2000),
        css: '.v0 .cell>*{border:2px solid red;background:#fc0;border-radius:4px}.v1 .cell>*{-webkit-appearance:none;padding:4px}'
            + '.v2 .cell>*{accent-color:green;border:1px dotted blue}',
        action: 'style', variants: ['v0', 'v1', 'v2'], reps: 6, layoutToo: true,
    },
    StyleAdjustZoomedDark: {
        html: () => mixed(2000),
        css: '#root{color-scheme:dark}.v0 .cell>*{zoom:1.5}.v1 .cell>*{zoom:3}.v2 .cell>*{writing-mode:vertical-rl;direction:rtl}.v3 .cell>*{zoom:1}',
        action: 'style', variants: ['v0', 'v1', 'v2', 'v3'], reps: 4, layoutToo: true,
    },
    // With the setting off, the GPU process crashed on pages of mixed controls (2,000 and 1,000 of them; the NSCell-drawn
    // parts are the suspected cause, not shown), so these two shapes hold only the six CoreUI parts, no cell-drawn control.
    PaintControlParts: { html: () => groupedParts(1000), css: groupCSS + partsCSS, action: 'paint' },
    PaintControlPartsDark: { html: () => groupedParts(1000), css: groupCSS + partsCSS + '#root{color-scheme:dark;background:#222}', action: 'paint' },
    PaintVectorControls: { html: () => grouped(1000), css: groupCSS, action: 'paint' },
    PaintVectorControlsDark: { html: () => grouped(1000), css: groupCSS + '#root{color-scheme:dark;background:#222}', action: 'paint' },
    PaintAuthorStyled: {
        html: () => grouped(1000),
        css: groupCSS + '.cell>*{border:2px solid red;background:#fc0;border-radius:4px}.cell:nth-child(3n)>*{-webkit-appearance:none}',
        action: 'paint',
    },
    TextFieldLayout: { html: () => textFields(1000), css: widthCSS, action: 'layout', variants: widthVariants, reps: 5 },
    TextFieldLayoutControlParts: { html: () => textFields(1000), css: widthCSS, action: 'layout', variants: widthVariants, reps: 5 },
    MenuListLayout: {
        html: () => repeat(500, (i) => `<div><select style="${i % 4 == 0 ? 'width:50%' : ''}">${i % 7 == 0 ? `<optgroup label="Group ${i}">${options(i, 4, true)}</optgroup>` : options(i, 2 + i % 6, i % 2)}</select></div>`),
        css: fontCSS, action: 'layout', variants: fontVariants, reps: 12,
    },
    ButtonLayout: {
        html: () => repeat(1000, (i) => i % 3 == 0 ? `<div><button style="padding:${i % 5}px">${label(i, true)}</button></div>`
            : i % 3 == 1 ? `<div><input type=submit value="${label(i, true)}" style="width:${20 + i % 6 * 10}%"></div>`
            : `<div><button><span>${label(i)}</span><b>${i}</b></button></div>`),
        css: widthCSS, action: 'layout', variants: widthVariants, reps: 10,
    },
    FileInputLayout: {
        html: () => repeat(300, (i) => `<div><input type=file${i % 2 ? ' multiple' : ''} style="font-size:${11 + i % 6}px"></div>`),
        css: fontCSS, action: 'layout', variants: fontVariants, reps: 24,
    },
    TextAreaLayout: {
        html: () => repeat(500, (i) => `<div><textarea rows=${2 + i % 4} cols=${10 + i % 20} style="${i % 3 == 0 ? 'width:70%' : ''}">${label(i, true)}\n${label(i + 1)}</textarea></div>`),
        css: widthCSS, action: 'layout', variants: widthVariants, reps: 15,
    },
    RangeMeterProgressLayout: {
        html: () => '<datalist id=ticks><option value=0><option value=25><option value=50><option value=100></datalist>'
            + repeat(1500, (i) => i % 5 == 0 ? `<div><input type=range min=0 max=100 value=${i % 101} list=ticks style="width:${30 + i % 5 * 10}%"></div>`
                : i % 5 == 1 ? `<div><input type=range value=${i % 101} orient=vertical style="writing-mode:vertical-lr;height:60px" list=ticks></div>`
                : i % 5 == 2 ? `<div><progress max=100 value=${i % 101} style="width:${30 + i % 5 * 10}%"></progress></div>`
                : i % 5 == 3 ? `<div><meter min=0 max=100 low=25 high=75 value=${i % 101} style="width:${30 + i % 5 * 10}%"></meter></div>`
                : `<div><input type=number value=${i} style="font-size:${11 + i % 6}px"></div>`),
        css: widthCSS, action: 'layout', variants: widthVariants, reps: 4,
    },
    AttachmentLayout: {
        html: () => repeat(500, (i) => `<div><attachment title="${label(i, true)}.png" subtitle="${i * 37 % 900} KB" action="Open" type="image/png"${i % 4 == 0 ? ' progress=0.5' : ''} style="font-size:${11 + i % 6}px"></attachment></div>`),
        css: fontCSS, action: 'layout', variants: fontVariants, reps: 2,
    },
    ListBoxLayout: {
        html: () => repeat(300, (i) => `<div><select multiple size=${3 + i % 5} style="width:${100 + i % 5 * 40}px">${options(i, 20, true)}</select></div>`),
        css: fontCSS, action: 'layout', variants: fontVariants, reps: 15,
    },
    ListBoxScroll: {
        html: () => `<select id=list multiple size=20 style="width:300px;height:400px">${repeat(1000, (i) => (i % 100 == 0 ? `${i ? '</optgroup>' : ''}<optgroup label="Group ${i / 100}">` : '')
            + `<option${i % 17 == 0 ? ' disabled' : ''}>${label(i, true)}</option>`)}</optgroup></select>`,
        css: '', action: 'scroll', steps: 1600,
    },
    ListBoxPaint: {
        html: () => `<select id=list multiple size=30 style="width:300px;height:780px">${repeat(1000, (i) => `<option${i % 17 == 0 ? ' disabled' : ''}${i % 41 == 0 ? ' selected' : ''}>${label(i, true)}</option>`)}</select>`
            + '<div class=blank style="width:300px;height:780px"></div>',
        css: '.blank{display:block}', action: 'scrollPaint',
    },
    SystemColors: { html: () => null, css: '', action: 'colors', reps: 40 },
    SystemColorsSystemAppearance: { html: () => null, css: '', action: 'colors', reps: 40 },
    SystemColorsAppearanceFlip: { html: () => null, css: '', action: 'colors', reps: 10 },
};

const standardColors = ['canvas', 'canvastext', 'linktext', 'visitedtext', 'activetext', 'buttonface', 'buttontext', 'buttonborder', 'field', 'fieldtext',
    'highlight', 'highlighttext', 'selecteditem', 'selecteditemtext', 'mark', 'marktext', 'graytext', 'accentcolor', 'accentcolortext',
    'activeborder', 'activecaption', 'appworkspace', 'background', 'buttonhighlight', 'buttonshadow', 'captiontext', 'inactiveborder',
    'inactivecaption', 'inactivecaptiontext', 'infobackground', 'infotext', 'menutext', 'scrollbar', 'threeddarkshadow', 'threedface',
    'threedhighlight', 'threedlightshadow', 'threedshadow', 'window', 'windowframe', 'windowtext',
    '-webkit-link', '-webkit-activelink', '-webkit-focus-ring-color', '-webkit-text'];
const appleColors = ['header-text', 'text-background', 'control-background', 'placeholder-text', 'label', 'secondary-label', 'tertiary-label',
    'tertiary-fill', 'quaternary-label', 'quinary-label', 'grid', 'separator', 'container-border', 'background', 'secondary-background',
    'tertiary-background', 'grouped-background', 'secondary-grouped-background', 'tertiary-grouped-background', 'selected-content-background',
    'unemphasized-selected-content-background', 'blue', 'brown', 'gray', 'green', 'orange', 'pink', 'purple', 'red', 'yellow',
    'app-highlight-background', 'alternate-selected-text', 'control-accent', 'even-alternating-content-background',
    'odd-alternating-content-background', 'selected-text', 'unemphasized-selected-text', 'selected-text-background',
    'unemphasized-selected-text-background', 'find-highlight-background', 'opaque-fill', 'opaque-secondary-fill'].map((name) => '-apple-system-' + name);
const colorNames = standardColors.concat(appleColors);
const schemes = ['normal', 'light', 'dark', 'light dark'];
const colorProperties = ['color', 'background-color', 'border-top-color'];

let current = null;
let currentSpec = null;
let bytes = 0;
let scrollLimit = 0;

const setup = (name) => {
    const spec = specs[name];
    if (!spec)
        throw new Error('no shape ' + name);
    current = name;
    currentSpec = spec;
    document.head.innerHTML = '<style>' + baseCSS + spec.css + '</style>';
    document.body.innerHTML = '<div id=root></div>';
    const root = rootElement();
    if (spec.action == 'colors') {
        let html = '';
        let valid = 0;
        for (const colorName of colorNames) {
            for (const scheme of schemes) {
                if (CSS.supports('color', colorName))
                    ++valid;
                html += `<div style="color-scheme:${scheme};color:${colorName};background-color:${colorName};border:1px solid ${colorName}">x</div>`;
            }
        }
        root.innerHTML = html;
        document.head.innerHTML = '<style>html,body{margin:0}#root.f0{font-size:13px}#root.f1{font-size:14px}</style>';
        spec.valid = valid;
    } else
        root.innerHTML = spec.html();
    if ((spec.action == 'paint' || spec.action == 'scrollPaint') && !window.internals)
        throw new Error('window.internals is not injected');
    if (spec.action == 'paint' || spec.action == 'layout' || spec.action == 'style') {
        let index = 0;
        for (const checkbox of root.querySelectorAll('input[type=checkbox]'))
            checkbox.indeterminate = index++ % 5 == 0;
    }
    bytes = root.innerHTML.length;
    flushStyle();
    flushLayout();
    if (spec.action == 'scroll' || spec.action == 'scrollPaint') {
        const list = document.getElementById('list');
        scrollLimit = list.scrollHeight - list.clientHeight;
    }
    return { ok: true, bytes };
};

const hashStyles = (hash) => {
    const properties = ['width', 'height', 'paddingTop', 'paddingRight', 'paddingBottom', 'paddingLeft', 'borderTopWidth', 'borderLeftWidth',
        'fontSize', 'lineHeight', 'boxShadow', 'appearance', 'minWidth', 'color', 'backgroundColor'];
    const elements = rootElement().querySelectorAll('input,select,button,textarea,progress,meter,attachment');
    hash.num(elements.length);
    for (const element of elements) {
        const style = getComputedStyle(element);
        for (const property of properties)
            hash.str(style[property]);
        hash.num(element.offsetWidth);
        hash.num(element.offsetHeight);
        hash.num(element.offsetLeft);
        hash.num(element.offsetTop);
    }
    hash.num(rootElement().offsetHeight);
};

const hashColors = (hash) => {
    hash.num(currentSpec.valid);
    for (const element of rootElement().children) {
        const style = getComputedStyle(element);
        hash.str(style.color);
        hash.str(style.backgroundColor);
        hash.str(style.borderTopColor);
    }
};

// The pixels of the snapshots, and a guard that they are not blank (a node outside what the snapshot paints).
const hashImages = (hash, images) => {
    hash.num(images.length);
    let differing = 0;
    for (const image of images) {
        hash.num(image.width);
        hash.num(image.height);
        const bytes = image.data;
        const words = bytes.byteOffset % 4 ? new Uint32Array(bytes.slice().buffer) : new Uint32Array(bytes.buffer, bytes.byteOffset, bytes.byteLength >> 2);
        const first = words[0];
        for (let i = 0; i < words.length; ++i) {
            if (words[i] != first)
                ++differing;
            hash.word(words[i]);
        }
    }
    if (!differing)
        throw new Error('the snapshots are blank');
};

// A paint shape's pass flips the states the controls paint: checked and indeterminate, the values of ranges,
// progress bars and meters. Pass 0's states are the shape's digest.
const invalidate = (pass) => {
    const root = rootElement();
    const odd = pass & 1;
    let index = 0;
    for (const input of root.querySelectorAll('input[type=checkbox],input[type=radio]')) {
        input.checked = (index++ + odd) % 2 == 0;
        input.indeterminate = input.type == 'checkbox' && (index + pass) % 5 == 0;
    }
    index = 0;
    for (const element of root.querySelectorAll('progress,meter,input[type=range]'))
        element.value = (index++ * 13 + pass * 7) % 101;
};

const run = (name, pass, wantDigest) => {
    if (name != current)
        throw new Error('shape not set up: ' + name);
    const spec = currentSpec;
    const root = rootElement();
    const hash = new Hash();
    let ms = 0;
    let baselineMs = 0;
    switch (spec.action) {
    case 'style':
        ms = timed(() => {
            for (let rep = 0; rep < (spec.reps || 1); ++rep) {
                root.className = spec.variants[(pass * (spec.reps || 1) + rep + 1) % spec.variants.length];
                flushStyle();
                if (spec.layoutToo)
                    flushLayout();
            }
        });
        if (wantDigest) {
            flushLayout();
            hashStyles(hash);
        }
        break;
    case 'layout':
        ms = timed(() => {
            for (let rep = 0; rep < (spec.reps || 1); ++rep) {
                root.className = spec.variants[(pass * (spec.reps || 1) + rep + 1) % spec.variants.length];
                flushLayout();
            }
        });
        if (wantDigest)
            hashStyles(hash);
        break;
    case 'scroll': {
        const list = document.getElementById('list');
        const positions = [];
        ms = timed(() => {
            for (let step = 0; step < spec.steps; ++step) {
                list.scrollTop = (step * 53 + pass * 7) % (scrollLimit + 1);
                positions.push(list.scrollTop);
                list.selectedIndex = (step * 41 + pass) % 1000;
                positions.push(list.scrollTop);
            }
        });
        if (wantDigest) {
            hash.num(scrollLimit);
            hash.num(list.clientHeight);
            for (const position of positions)
                hash.num(position);
            hash.num(list.selectedIndex);
        }
        break;
    }
    case 'scrollPaint': {
        const list = document.getElementById('list');
        const blank = root.querySelector('.blank');
        const positions = [];
        const images = [];
        // Setting the scroll position and laying out are outside the time; the snapshot of each stop is inside it.
        for (let stop = 0; stop < 8; ++stop) {
            list.scrollTop = (((stop + pass) % 8) * 1261) % (scrollLimit + 1);
            positions.push(list.scrollTop);
            flushLayout();
            ms += timed(() => images.push(internals.snapshotNode(list)));
        }
        baselineMs = timed(() => { for (let stop = 0; stop < 8; ++stop) internals.snapshotNode(blank); });
        if (wantDigest) {
            for (const position of positions)
                hash.num(position);
            hashImages(hash, images);
        }
        break;
    }
    case 'colors':
        ms = timed(() => {
            for (let rep = 0; rep < spec.reps; ++rep) {
                root.className = rep & 1 ? 'f1' : 'f0';
                flushStyle();
            }
        });
        if (wantDigest)
            hashColors(hash);
        break;
    case 'paint': {
        invalidate(pass);
        flushLayout();
        const targets = root.querySelectorAll('.grp');
        const blank = root.querySelector('.blank');
        const images = [];
        ms = timed(() => { for (const target of targets) images.push(internals.snapshotNode(target)); });
        baselineMs = timed(() => { for (let i = 0; i < targets.length; ++i) internals.snapshotNode(blank); });
        if (wantDigest)
            hashImages(hash, images);
        break;
    }
    }
    const result = { ms, baselineMs, bytes, checksum: wantDigest ? hash.hex() : '' };
    for (const key of ['ms', 'baselineMs', 'bytes']) {
        if (typeof result[key] != 'number' || !isFinite(result[key]))
            throw new Error(`${name}: ${key} is ${result[key]} (${typeof result[key]})`);
    }
    return result;
};

return { setup, run };
})();
)BENCH"_s;

} // namespace TestWebKitAPI::FormControlsBenchInputs
