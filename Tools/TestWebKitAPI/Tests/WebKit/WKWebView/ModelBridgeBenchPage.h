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

#include <wtf/text/ASCIILiteral.h>

namespace TestWebKitAPI::ModelBridgeBenchInputs {

// The page's side of ModelBridgeBench.mm. bench.run(name, pass, cssWidth, cssHeight) runs one pass of a shape through
// the <model> element: it loads the shape's USDZ file or files (each served at /<file>.usdz) into <model> elements and
// returns { ms, bytes, checksum, note }. ms is the time from inserting or retargeting an element to its ready promise
// (and, for RenderDispatch, to the last frame); the checksum is a 64-bit FNV-1a over the outcome of each load and the
// bounding box the web process merged from the meshes it sent (boundingBoxCenter and boundingBoxExtents), which differs
// when the geometry the loader produced, or what the GPU process accepted, differs. No URL goes into it.
static constexpr auto pageScript = R"BENCH(
const bench = (() => {
    const modelBytes = { };
    let hash = 0xcbf29ce484222325n;
    const feed = text => {
        for (let i = 0; i < text.length; ++i)
            hash = ((hash ^ BigInt(text.charCodeAt(i))) * 0x100000001b3n) & 0xffffffffffffffffn;
    };
    const notes = [];
    let lastBounds = '';
    const fixed = value => Number.isFinite(value) ? value.toFixed(3) : String(value);
    const waitReady = (model, milliseconds) => Promise.race([
        model.ready.then(() => 'ready', error => 'failed'),
        new Promise(resolve => setTimeout(() => resolve('timeout'), milliseconds))
    ]);
    const describeBounds = model => {
        try {
            const c = model.boundingBoxCenter, e = model.boundingBoxExtents;
            return [c.x, c.y, c.z, e.x, e.y, e.z].map(fixed).join(',');
        } catch (error) {
            notes.push('no bounding box: ' + error);
            return 'none';
        }
    };
    const makeModel = (file, width, height) => {
        const model = document.createElement('model');
        model.style.width = width + 'px';
        model.style.height = height + 'px';
        model.setAttribute('src', file);
        return model;
    };
    // Inserts a model, waits for its ready promise, and feeds the outcome into the checksum.
    const loadInto = async (file, width, height, keep) => {
        const model = makeModel(file, width, height);
        document.body.appendChild(model);
        const state = await waitReady(model, 30000);
        lastBounds = state + ' ' + describeBounds(model);
        feed(state + ':' + describeBounds(model) + ';');
        if (state != 'ready')
            notes.push(file + ' ' + state);
        if (!keep)
            model.remove();
        return model;
    };
    const frame = () => new Promise(resolve => requestAnimationFrame(() => resolve()));
    const settle = async () => { await frame(); await frame(); };

    const shapes = {
        // One model of many meshes with several parts each: the receiver's checks over a batch.
        async UpdateModelChecks(pass, w, h) {
            await loadInto('/models.usdz', w, h, false);
        },
        // One mesh of about 1 MB of vertex data and 64 parts.
        async UpdateMeshConvert(pass, w, h) {
            await loadInto('/models.usdz', w, h, false);
        },
        // One material of a 200-node graph.
        async MaterialGraphConvert(pass, w, h) {
            await loadInto('/models.usdz', w, h, false);
        },
        // One 2 MB texture.
        async TextureUpdate(pass, w, h) {
            await loadInto('/models.usdz', w, h, false);
        },
        // The loader's whole output (meshes, materials, a texture) to the proxy: a mixed model.
        async LoaderToProxy(pass, w, h) {
            await loadInto('/models.usdz', w, h, false);
        },
        // Render requests: one transform change and one frame, repeatedly, on a loaded tiny model.
        async RenderDispatch(pass, w, h) {
            const model = await loadInto('/models.usdz', w, h, true);
            let matrixText = '';
            const frames = 60;
            for (let i = 0; i < frames; ++i) {
                try {
                    model.entityTransform = new DOMMatrix([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, (i % 7) * 0.01, 0, 0, 1]);
                } catch (error) {
                    if (!notes.includes('no entityTransform'))
                        notes.push('no entityTransform');
                }
                await frame();
            }
            try {
                matrixText = Array.from(model.entityTransform.toFloat32Array()).map(fixed).join(',');
            } catch (error) {
                matrixText = 'none';
            }
            feed('frames=' + frames + ';transform=' + matrixText + ';');
            model.remove();
        },
        // createModelBacking: a new element on a tiny model, many times (the last element's removal drops the backing).
        async CreateModelBacking(pass, w, h) {
            for (let i = 0; i < 8; ++i)
                await loadInto('/models.usdz', w, h, false);
        },
        // State across calls: one element whose source alternates between two models, so that the GPU process
        // keeps and forgets mesh descriptors across updates and removals.
        async ReloadState(pass, w, h) {
            const model = makeModel('/models.usdz', w, h);
            document.body.appendChild(model);
            for (let i = 0; i < 6; ++i) {
                const file = i % 2 ? '/models.usdz' : '/models2.usdz';
                model.setAttribute('src', file);
                const state = await waitReady(model, 30000);
                feed('reload' + i + ':' + state + ':' + describeBounds(model) + ';');
                if (state != 'ready')
                    notes.push('reload ' + i + ' ' + state);
                await settle();
            }
            model.remove();
        },
        // The 16,384 texture dimension limit: a backing exactly 16,384 device pixels wide (the height is one pixel)
        // must load; 'over' asks for 16,385 and the GPU process refuses the message.
        async BackingLimits(pass, w, h) {
            const scale = window.devicePixelRatio || 1;
            await loadInto('/models.usdz', 16384 / scale, 1, false);
        },
        async BackingLimitsOver(pass, w, h) {
            const scale = window.devicePixelRatio || 1;
            await loadInto('/models.usdz', (16384 + 1) / scale, 1, false);
        }
    };

    return {
        async setup(name) {
            if (!shapes[name])
                throw new Error('unknown shape ' + name);
            // Fetch the files once so that no pass times the network.
            // The server fatally rejects a path it was not given, so only ReloadState asks for the second file.
            for (const file of name == 'ReloadState' ? ['/models.usdz', '/models2.usdz'] : ['/models.usdz']) {
                const response = await fetch(file);
                if (response.ok)
                    modelBytes[file] = (await response.arrayBuffer()).byteLength;
            }
            return true;
        },
        async run(name, pass, width, height) {
            hash = 0xcbf29ce484222325n;
            notes.length = 0;
            lastBounds = '';
            const start = performance.now();
            await shapes[name](pass, width, height);
            const ms = performance.now() - start;
            await settle();
            const bytes = (modelBytes['/models.usdz'] || 0) * (name == 'CreateModelBacking' ? 8 : name == 'ReloadState' ? 3 : 1)
                + (name == 'ReloadState' ? (modelBytes['/models2.usdz'] || 0) * 3 : 0);
            return { ms, bytes, checksum: hash.toString(16), note: notes.join('; '), last: lastBounds };
        }
    };
})();
)BENCH"_s;

} // namespace TestWebKitAPI::ModelBridgeBenchInputs
