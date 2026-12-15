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

#include "Helpers/Test.h"
#include <cstdlib>
#include <string>
#include <string_view>
#include <wtf/MonotonicTime.h>
#include <wtf/StdLibExtras.h>
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/WTFString.h>

// The inputs and the driver of WebGLBench: the WebGL contexts' DOM API driven from page script, the way a page reaches it.
// One page script serves both paths. WebGLBenchOverIPC.mm loads it in a WKWebView, whose web process sends each call to
// the GPU process; WebGLBenchInProcess.mm loads it in a WebKitLegacy WebView, whose contexts run in the test process.
//
// Every shape is a synchronous function of the page, bench.run(name, pass), that issues its calls, ends with a call that
// waits for them (readPixels, getBufferSubData or getError after a finish) and returns "<ms>|<bytes>|<checksum>": the time
// of the calls, a nominal count of the bytes the pass moves, and a 64-bit digest, as 16 hex digits, of what the pass
// observed (return values, errors, read pixels and buffers). The inputs are a function of nothing but fixed seeds, so
// every pass has the same checksum. The recorded values are the machine's own: drawn pixels are flat colours at pixel
// boundaries and textures are sampled at texel centres, so they do not depend on a rasteriser's rounding, and values
// that are the driver's (limits, strings) are reduced to what is true of every driver.

namespace TestWebKitAPI::WebGLBenchInputs {

enum class Path : bool { InProcess, OverIPC };

struct Shape {
    ASCIILiteral name;
    // The checksum of one pass, recorded from the C++ implementation; a mismatch prints the pass's value.
    ASCIILiteral recordedInProcess;
    ASCIILiteral recordedOverIPC;
    unsigned iterations; // passes in the timed run over IPC; 0 runs passes until a second has gone, and prints their count
    unsigned iterationsInProcess; // the same for the in-process path, whose passes are faster
};

inline constexpr Shape drawLoop { "DrawLoop"_s, "ddb9706c6cba69e9"_s, "ddb9706c6cba69e9"_s, 300, 300 };
inline constexpr Shape uniformUploads { "UniformUploads"_s, "c65e8a0cb929dc47"_s, "c65e8a0cb929dc47"_s, 360, 360 };
inline constexpr Shape bufferUploads { "BufferUploads"_s, "2e036847a85c4e71"_s, "2e036847a85c4e71"_s, 4000, 4000 };
inline constexpr Shape texImageUploads { "TexImageUploads"_s, "f9f20464b3d43e92"_s, "f9f20464b3d43e92"_s, 65, 65 };
inline constexpr Shape stateQueries { "StateQueries"_s, "691575337794f003"_s, "691575337794f003"_s, 3, 1000 };
inline constexpr Shape objectChurn { "ObjectChurn"_s, "c14cd914ff922e1c"_s, "c14cd914ff922e1c"_s, 7, 40 };
inline constexpr Shape readPixels { "ReadPixels"_s, "827cc07774106f98"_s, "827cc07774106f98"_s, 90, 90 };
inline constexpr Shape conformanceMix { "ConformanceMix"_s, "e5de19f98bcf9d8b"_s, "e5de19f98bcf9d8b"_s, 60, 60 };

inline bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && std::string_view(value) != "0";
}

struct PassResult {
    bool succeeded { false };
    double milliseconds { 0 };
    double bytes { 0 };
    std::string checksum;
    std::string error;
};

inline PassResult parsePass(const std::string& reply)
{
    PassResult result;
    auto first = reply.find('|');
    auto second = first == std::string::npos ? first : reply.find('|', first + 1);
    if (second == std::string::npos) {
        result.error = reply;
        return result;
    }
    result.succeeded = true;
    result.milliseconds = atof(reply.substr(0, first).c_str());
    result.bytes = atof(reply.substr(first + 1, second - first - 1).c_str());
    result.checksum = reply.substr(second + 1);
    return result;
}

// A Host has `std::string evaluate(const char* script)`, which runs the script in the page and returns its string value.
template<typename Host>
PassResult runPass(Host& host, const Shape& shape, unsigned pass)
{
    auto script = std::string("bench.run('") + shape.name.characters() + "', " + std::to_string(pass) + ")";
    auto result = parsePass(host.evaluate(script.c_str()));
    EXPECT_TRUE(result.succeeded) << "pass " << pass << " of " << shape.name.characters() << ": " << result.error;
    return result;
}

// The first pass checks its checksum; with WEBKIT_RUN_BENCHMARKS=1 the timed run repeats it (each pass equal to the
// first) for the shape's passes, or for a second. Prints `<name>: <ms> ms <n> MB/s checksum=<digest>`.
template<typename Host>
void runShape(Host& host, const Shape& shape, Path path)
{
    auto setup = host.evaluate((std::string("bench.setup('") + shape.name.characters() + "')").c_str());
    ASSERT_EQ(setup, "ok") << setup;

    auto first = runPass(host, shape, 0);
    ASSERT_TRUE(first.succeeded);
    auto recorded = path == Path::InProcess ? shape.recordedInProcess : shape.recordedOverIPC;
    EXPECT_EQ(first.checksum, std::string(recorded.characters())) << "checksum=" << first.checksum;

    double milliseconds = first.milliseconds;
    double bytes = first.bytes;
    unsigned passes = 1;
    unsigned iterations = path == Path::InProcess ? shape.iterationsInProcess : shape.iterations;
    if (runsBenchmarks()) {
        milliseconds = 0;
        bytes = 0;
        passes = 0;
        for (unsigned i = 0; iterations ? i < iterations : milliseconds < 1000; ++i) {
            auto result = runPass(host, shape, i + 1);
            if (!result.succeeded)
                return;
            EXPECT_EQ(result.checksum, first.checksum);
            milliseconds += result.milliseconds;
            bytes += result.bytes;
            ++passes;
        }
    }
    auto name = makeString(shape.name, path == Path::InProcess ? "InProcess"_s : "OverIPC"_s);
    SAFE_PRINTF("%s: %.1f ms %.3f MB/s checksum=%s\n", makeUTF8CString(name), milliseconds, milliseconds ? bytes / (milliseconds * 1000) : 0.0, ASCIICString(first.checksum));
    SAFE_PRINTF("%s: %u passes\n", makeUTF8CString(name), passes);
    fflush(stdout);
}

// The page. `bench.setup(name)` makes the shape's contexts, programs and data and returns "ok"; `bench.run(name, pass)`
// is one pass.
inline constexpr auto pageScript = R"WEBGLBENCH(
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
    bytes(u8) {
        this.num(u8.length);
        for (let i = 0; i < u8.length; ++i) this.byte(u8[i]);
    }
    value(v) {
        if (v === null) { this.byte(1); return; }
        if (v === undefined) { this.byte(2); return; }
        switch (typeof v) {
        case 'number': this.byte(3); this.str(Number.isInteger(v) ? v : v.toFixed(6)); return;
        case 'boolean': this.byte(v ? 4 : 5); return;
        case 'string': this.byte(6); this.str(v); return;
        }
        if (ArrayBuffer.isView(v)) { this.byte(7); this.bytes(new Uint8Array(v.buffer, v.byteOffset, v.byteLength)); return; }
        if (Array.isArray(v)) { this.byte(8); this.num(v.length); for (const e of v) this.value(e); return; }
        this.byte(9); // an object: only that it is one
    }
    hex() { return this.a.toString(16).padStart(8, '0') + this.b.toString(16).padStart(8, '0'); }
}

function rng(seed) {
    let state = seed >>> 0;
    return () => { state = (Math.imul(state, 1664525) + 1013904223) >>> 0; return state >>> 8; };
}

const attributes = { antialias: false, alpha: true, premultipliedAlpha: true, depth: false, stencil: false, preserveDrawingBuffer: true };

function makeContext(type, size) {
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const gl = canvas.getContext(type, attributes);
    if (!gl)
        throw new Error('no ' + type + ' context');
    return gl;
}

function compile(gl, vertexSource, fragmentSource, locations) {
    const make = (type, source) => {
        const shader = gl.createShader(type);
        gl.shaderSource(shader, source);
        gl.compileShader(shader);
        if (!gl.getShaderParameter(shader, gl.COMPILE_STATUS))
            throw new Error('shader: ' + gl.getShaderInfoLog(shader));
        return shader;
    };
    const program = gl.createProgram();
    const vertex = make(gl.VERTEX_SHADER, vertexSource), fragment = make(gl.FRAGMENT_SHADER, fragmentSource);
    gl.attachShader(program, vertex);
    gl.attachShader(program, fragment);
    for (const name in (locations || { }))
        gl.bindAttribLocation(program, locations[name], name);
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS))
        throw new Error('link: ' + gl.getProgramInfoLog(program));
    return { program, vertex, fragment };
}

const flatVertex = 'attribute vec2 a_pos; uniform mat4 u_m; void main() { gl_Position = u_m * vec4(a_pos, 0.0, 1.0); }';
const flatFragment = 'precision mediump float; uniform vec4 u_color; void main() { gl_FragColor = u_color; }';
const quadPositions = new Float32Array([-1, -1, 1, -1, -1, 1, 1, 1]);
const quadElements = new Uint8Array([0, 1, 2, 2, 1, 3]);
const identity = (scale) => new Float32Array([scale, 0, 0, 0, 0, scale, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);

function readBack(gl, x, y, w, h) {
    const pixels = new Uint8Array(w * h * 4);
    gl.readPixels(x, y, w, h, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
    return pixels;
}

// A shape is { setup(), run() }: run returns { bytes, observed: [values to hash] } and the page times the whole call.
const shapes = { };
let current = null;

shapes.DrawLoop = {
    setup() {
        const gl = makeContext('webgl', 64);
        const { program } = compile(gl, flatVertex, flatFragment, { a_pos: 0 });
        gl.useProgram(program);
        const vertices = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, vertices);
        gl.bufferData(gl.ARRAY_BUFFER, quadPositions, gl.STATIC_DRAW);
        const elements = gl.createBuffer();
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, elements);
        gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, quadElements, gl.STATIC_DRAW);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
        return { gl, color: gl.getUniformLocation(program, 'u_color'), matrix: gl.getUniformLocation(program, 'u_m'), matrices: [identity(1), identity(0.5), identity(0.25)] };
    },
    run(c) {
        const { gl } = c;
        const count = 2000;
        gl.disable(gl.SCISSOR_TEST);
        gl.viewport(0, 0, 64, 64);
        gl.clearColor(0, 0, 0, 1);
        gl.clear(gl.COLOR_BUFFER_BIT);
        for (let i = 0; i < count; ++i) {
            gl.viewport((i % 8) * 8, ((i >> 3) % 8) * 8, 8, 8);
            gl.uniform4f(c.color, (i % 5) / 4, ((i >> 2) % 5) / 4, ((i >> 4) % 5) / 4, 1);
            gl.uniformMatrix4fv(c.matrix, false, c.matrices[i % 3]);
            if (i & 1)
                gl.drawElements(gl.TRIANGLES, 6, gl.UNSIGNED_BYTE, 0);
            else
                gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
        }
        const pixels = readBack(gl, 0, 0, 64, 64);
        return { bytes: count * 80, observed: [gl.getError(), pixels] };
    }
};

shapes.UniformUploads = {
    setup() {
        const gl = makeContext('webgl', 16);
        const fragment = `precision highp float; precision highp int;
            uniform float u_f; uniform vec2 u_v2; uniform vec3 u_v3; uniform vec4 u_v4[4];
            uniform mat2 u_m2; uniform mat3 u_m3; uniform mat4 u_m4; uniform int u_i; uniform ivec4 u_i4;
            void main() {
                vec4 c = u_v4[0] + u_v4[1] + u_v4[2] + u_v4[3] + u_m4 * u_v4[0];
                c.xy += u_v2 + u_m2 * u_v2; c.xyz += u_v3 + u_m3 * u_v3;
                c.w += u_f + float(u_i) + float(u_i4.x + u_i4.y + u_i4.z + u_i4.w);
                gl_FragColor = c;
            }`;
        const { program } = compile(gl, 'attribute vec2 a_pos; void main() { gl_Position = vec4(a_pos, 0.0, 1.0); }', fragment, { a_pos: 0 });
        gl.useProgram(program);
        const buffer = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
        gl.bufferData(gl.ARRAY_BUFFER, quadPositions, gl.STATIC_DRAW);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
        const next = rng(0x5eed1);
        const pool = new Float32Array(2048);
        for (let i = 0; i < pool.length; ++i)
            pool[i] = (next() & 255) / 16;
        const ints = new Int32Array(64);
        for (let i = 0; i < ints.length; ++i)
            ints[i] = (next() & 1023) - 512;
        const views = (length) => { const list = []; for (let offset = 0; offset + length <= 512; offset += length) list.push(pool.subarray(offset, offset + length)); return list; };
        const location = (name) => gl.getUniformLocation(program, name);
        return { gl, program, pool, ints, v2: views(2), v3: views(3), v4: views(16), m2: views(4), m3: views(9), m4: views(16),
            f: location('u_f'), v2l: location('u_v2'), v3l: location('u_v3'), v4l: location('u_v4'), v4l1: location('u_v4[1]'),
            m2l: location('u_m2'), m3l: location('u_m3'), m4l: location('u_m4'), il: location('u_i'), i4l: location('u_i4') };
    },
    run(c) {
        const { gl } = c;
        const count = 3000;
        let floats = 0;
        for (let i = 0; i < count; ++i) {
            const k = i & 31;
            gl.uniform1f(c.f, c.pool[i & 1023]);
            gl.uniform2f(c.v2l, c.pool[i & 511], c.pool[(i + 1) & 511]);
            gl.uniform3f(c.v3l, c.pool[i & 255], c.pool[(i + 1) & 255], c.pool[(i + 2) & 255]);
            gl.uniform4f(c.v4l1, c.pool[i & 127], c.pool[(i + 1) & 127], c.pool[(i + 2) & 127], c.pool[(i + 3) & 127]);
            gl.uniform1fv(c.f, c.pool.subarray(k, k + 1));
            gl.uniform2fv(c.v2l, c.v2[k]);
            gl.uniform3fv(c.v3l, c.v3[k]);
            gl.uniform4fv(c.v4l, c.v4[k]);
            gl.uniform3fv(c.v3l, [c.pool[k], c.pool[k + 1], c.pool[k + 2]]);
            gl.uniformMatrix2fv(c.m2l, false, c.m2[k]);
            gl.uniformMatrix3fv(c.m3l, false, c.m3[k]);
            gl.uniformMatrix4fv(c.m4l, false, c.m4[k]);
            gl.uniformMatrix4fv(c.m4l, false, [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, k, 0, 0, 1]);
            gl.uniform1i(c.il, c.ints[k]);
            gl.uniform4iv(c.i4l, c.ints.subarray(k, k + 4));
            floats += 1 + 2 + 3 + 4 + 1 + 2 + 3 + 16 + 3 + 4 + 9 + 16 + 16 + 1 + 4;
            if ((i & 63) == 63)
                gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
        }
        // What the last calls left, read back through the context.
        const observed = [gl.getError()];
        for (const [location, size] of [[c.f, 0], [c.v2l, 0], [c.v3l, 0], [c.v4l1, 0], [c.m2l, 0], [c.m3l, 0], [c.m4l, 0], [c.il, 0], [c.i4l, 0]])
            observed.push(gl.getUniform(c.program, location));
        return { bytes: floats * 4, observed };
    }
};

shapes.BufferUploads = {
    setup() {
        const gl = makeContext('webgl2', 16);
        const next = rng(0xb0ff3);
        const floats = new Float32Array(16384);
        for (let i = 0; i < floats.length; ++i) floats[i] = (next() & 1023) / 8;
        const shorts = new Uint16Array(32768);
        for (let i = 0; i < shorts.length; ++i) shorts[i] = next() & 0xffff;
        const raw = new Uint8Array(16384);
        for (let i = 0; i < raw.length; ++i) raw[i] = next() & 255;
        return { gl, floats, shorts, raw: raw.buffer, vertices: gl.createBuffer(), elements: gl.createBuffer(), readFloats: new Float32Array(16384), readShorts: new Uint16Array(32768) };
    },
    run(c) {
        const { gl } = c;
        const count = 48;
        let bytes = 0;
        for (let i = 0; i < count; ++i) {
            gl.bindBuffer(gl.ARRAY_BUFFER, c.vertices);
            gl.bufferData(gl.ARRAY_BUFFER, c.floats, gl.DYNAMIC_DRAW);
            gl.bufferSubData(gl.ARRAY_BUFFER, 4096 * (i % 8), c.floats.subarray(0, 4096));
            gl.bufferSubData(gl.ARRAY_BUFFER, 0, c.raw);
            gl.bufferData(gl.ARRAY_BUFFER, c.floats, gl.STREAM_DRAW, 1024, 4096);
            gl.bufferSubData(gl.ARRAY_BUFFER, 64, c.floats, 256, 2048);
            gl.bufferData(gl.ARRAY_BUFFER, 65536, gl.DYNAMIC_DRAW);
            gl.bufferSubData(gl.ARRAY_BUFFER, 0, c.floats);
            gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, c.elements);
            gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, c.shorts, gl.STATIC_DRAW);
            gl.bufferSubData(gl.ELEMENT_ARRAY_BUFFER, 0, c.shorts.subarray(0, 2048));
            bytes += 65536 + 16384 + 16384 + 16384 + 8192 + 65536 + 65536 + 65536 + 4096;
        }
        const observed = [gl.getError()];
        gl.bindBuffer(gl.ARRAY_BUFFER, c.vertices);
        gl.getBufferSubData(gl.ARRAY_BUFFER, 0, c.readFloats);
        gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, c.elements);
        gl.getBufferSubData(gl.ELEMENT_ARRAY_BUFFER, 0, c.readShorts);
        observed.push(c.readFloats, c.readShorts, gl.getBufferParameter(gl.ARRAY_BUFFER, gl.BUFFER_SIZE), gl.getError());
        return { bytes, observed };
    }
};

shapes.TexImageUploads = {
    setup() {
        const gl = makeContext('webgl', 64);
        const { program } = compile(gl, 'attribute vec2 a_pos; varying vec2 v_uv; void main() { v_uv = a_pos * 0.5 + 0.5; gl_Position = vec4(a_pos, 0.0, 1.0); }',
            'precision mediump float; uniform sampler2D u_tex; varying vec2 v_uv; void main() { gl_FragColor = texture2D(u_tex, v_uv); }', { a_pos: 0 });
        gl.useProgram(program);
        const buffer = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
        gl.bufferData(gl.ARRAY_BUFFER, quadPositions, gl.STATIC_DRAW);
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
        const texture = gl.createTexture();
        gl.bindTexture(gl.TEXTURE_2D, texture);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
        const next = rng(0x7e47);
        const rgba = new Uint8Array(128 * 128 * 4);
        for (let i = 0; i < rgba.length; ++i) rgba[i] = next() & 255;
        const small = new Uint8Array(64 * 64 * 4);
        for (let i = 0; i < small.length; ++i) small[i] = next() & 255;
        const shorts = new Uint16Array(128 * 128);
        for (let i = 0; i < shorts.length; ++i) shorts[i] = next() & 0xffff;
        const imageBytes = new Uint8ClampedArray(128 * 128 * 4);
        for (let i = 0; i < imageBytes.length; ++i) imageBytes[i] = next() & 255;
        const smallImageBytes = new Uint8ClampedArray(64 * 64 * 4);
        for (let i = 0; i < smallImageBytes.length; ++i) smallImageBytes[i] = next() & 255;
        return { gl, rgba, small, shorts, rgb: rgba.subarray(0, 128 * 128 * 3), luminance: rgba.subarray(0, 128 * 128),
            image: new ImageData(imageBytes, 128, 128), smallImage: new ImageData(smallImageBytes, 64, 64), location: gl.getUniformLocation(program, 'u_tex') };
    },
    run(c) {
        const { gl } = c;
        const count = 24;
        let bytes = 0;
        const observed = [];
        gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
        for (let i = 0; i < count; ++i) {
            gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
            gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 128, 128, 0, gl.RGBA, gl.UNSIGNED_BYTE, c.rgba);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, 128, 128, 0, gl.RGB, gl.UNSIGNED_BYTE, c.rgb);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 128, 128, 0, gl.RGBA, gl.UNSIGNED_SHORT_4_4_4_4, c.shorts);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGB, 128, 128, 0, gl.RGB, gl.UNSIGNED_SHORT_5_6_5, c.shorts);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.LUMINANCE, 128, 128, 0, gl.LUMINANCE, gl.UNSIGNED_BYTE, c.luminance);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 128, 128, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
            gl.texSubImage2D(gl.TEXTURE_2D, 0, 16, 16, 64, 64, gl.RGBA, gl.UNSIGNED_BYTE, c.small);
            gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, c.image);
            gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, true);
            gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, c.image);
            gl.texSubImage2D(gl.TEXTURE_2D, 0, 8, 8, gl.RGBA, gl.UNSIGNED_BYTE, c.smallImage);
            bytes += 65536 + 49152 + 32768 + 32768 + 16384 + 16384 + 65536 + 65536 + 16384;
            if (i == count - 1)
                observed.push(gl.getError());
        }
        // The pass ends with a known 64 x 64 texture, drawn 1:1 to the canvas.
        gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
        gl.pixelStorei(gl.UNPACK_PREMULTIPLY_ALPHA_WEBGL, false);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 64, 64, 0, gl.RGBA, gl.UNSIGNED_BYTE, c.small);
        gl.texSubImage2D(gl.TEXTURE_2D, 0, 0, 0, gl.RGBA, gl.UNSIGNED_BYTE, c.smallImage);
        gl.uniform1i(c.location, 0);
        gl.viewport(0, 0, 64, 64);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
        observed.push(readBack(gl, 0, 0, 64, 64), gl.getError());
        return { bytes, observed };
    }
};

function stateContext(version) {
    const gl = makeContext(version, 32);
    const { program, vertex } = compile(gl, flatVertex, flatFragment, { a_pos: 0 });
    gl.useProgram(program);
    const buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, quadPositions, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 4, 4, 0, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(64));
    const framebuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, texture, 0);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.clearColor(0.25, 0.5, 0.75, 1);
    gl.viewport(1, 2, 20, 10);
    gl.scissor(3, 4, 5, 6);
    gl.lineWidth(1);
    gl.depthRange(0.25, 0.75);
    gl.colorMask(true, false, true, true);
    const state = { gl, program, vertex, buffer, texture, framebuffer };
    if (version == 'webgl2') {
        // A buffer to read back with getBufferSubData at both sides of the proxy's inline limit (RemoteGraphicsContextGLProxy.cpp,
        // getBufferSubDataInlineSizeLimit = 64 * KB): a read of at most 64 KB goes inline, one of more goes through shared memory.
        // COPY_READ_BUFFER, so the ARRAY_BUFFER binding the queries check is untouched.
        const next = rng(0x57a7e);
        const big = new Uint8Array(66560);
        for (let i = 0; i < big.length; ++i) big[i] = next() & 255;
        state.bigBuffer = gl.createBuffer();
        gl.bindBuffer(gl.COPY_READ_BUFFER, state.bigBuffer);
        gl.bufferData(gl.COPY_READ_BUFFER, big, gl.STATIC_READ);
        state.inlineRead = new Uint8Array(65536); // 64 KB: inline
        state.sharedRead = new Uint8Array(66560); // 65 KB: shared memory
    }
    return state;
}

shapes.StateQueries = {
    setup() { return { contexts: [stateContext('webgl'), stateContext('webgl2')] }; },
    run(c) {
        const count = 600;
        const observed = [];
        let queries = 0, bufferBytes = 0;
        for (const s of c.contexts) {
            const gl = s.gl;
            for (let i = 0; i < count; ++i) {
                const sample = i == count - 1 ? observed : [];
                sample.push(gl.getParameter(gl.BLEND_SRC_RGB), gl.getParameter(gl.BLEND_DST_RGB), gl.getParameter(gl.VIEWPORT), gl.getParameter(gl.SCISSOR_BOX),
                    gl.getParameter(gl.COLOR_CLEAR_VALUE), gl.getParameter(gl.COLOR_WRITEMASK), gl.getParameter(gl.DEPTH_RANGE), gl.getParameter(gl.LINE_WIDTH),
                    gl.getParameter(gl.ARRAY_BUFFER_BINDING) === s.buffer, gl.getParameter(gl.TEXTURE_BINDING_2D) === s.texture,
                    gl.getParameter(gl.CURRENT_PROGRAM) === s.program, gl.getParameter(gl.FRAMEBUFFER_BINDING), gl.getParameter(gl.ACTIVE_TEXTURE),
                    gl.getParameter(gl.UNPACK_ALIGNMENT), gl.getParameter(gl.CULL_FACE_MODE), gl.getParameter(gl.FRONT_FACE));
                sample.push(gl.getError(), gl.isEnabled(gl.BLEND), gl.isEnabled(gl.DEPTH_TEST), gl.isEnabled(gl.SCISSOR_TEST), gl.isBuffer(s.buffer), gl.isTexture(s.texture),
                    gl.isProgram(s.program), gl.isShader(s.vertex), gl.isFramebuffer(s.framebuffer));
                sample.push(gl.getShaderParameter(s.vertex, gl.COMPILE_STATUS), gl.getShaderParameter(s.vertex, gl.SHADER_TYPE),
                    gl.getProgramParameter(s.program, gl.LINK_STATUS), gl.getProgramParameter(s.program, gl.ACTIVE_UNIFORMS), gl.getProgramParameter(s.program, gl.ACTIVE_ATTRIBUTES),
                    gl.getProgramParameter(s.program, gl.ATTACHED_SHADERS), gl.getShaderSource(s.vertex).length);
                const uniform = gl.getActiveUniform(s.program, i & 1);
                const attribute = gl.getActiveAttrib(s.program, 0);
                sample.push(uniform.name, uniform.type, uniform.size, attribute.name, attribute.type, gl.getAttribLocation(s.program, 'a_pos'),
                    gl.getUniformLocation(s.program, 'u_color') !== null, gl.getUniformLocation(s.program, 'nonexistent'));
                sample.push(gl.getBufferParameter(gl.ARRAY_BUFFER, gl.BUFFER_SIZE), gl.getBufferParameter(gl.ARRAY_BUFFER, gl.BUFFER_USAGE),
                    gl.getTexParameter(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER), gl.getTexParameter(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S),
                    gl.getVertexAttrib(0, gl.VERTEX_ATTRIB_ARRAY_ENABLED), gl.getVertexAttrib(0, gl.VERTEX_ATTRIB_ARRAY_SIZE), gl.getVertexAttrib(0, gl.VERTEX_ATTRIB_ARRAY_TYPE),
                    gl.getVertexAttribOffset(0, gl.VERTEX_ATTRIB_ARRAY_POINTER), gl.getContextAttributes().alpha, gl.isContextLost(),
                    gl.getFramebufferAttachmentParameter(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE));
                gl.bindFramebuffer(gl.FRAMEBUFFER, s.framebuffer);
                sample.push(gl.checkFramebufferStatus(gl.FRAMEBUFFER), gl.getFramebufferAttachmentParameter(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.FRAMEBUFFER_ATTACHMENT_OBJECT_NAME) === s.texture);
                gl.bindFramebuffer(gl.FRAMEBUFFER, null);
                queries += 70;
                if (s.bigBuffer && (i % 25) == 24) {
                    // One synchronous read-back of each size every 25 iterations (24 a context a pass), over IPC two round trips.
                    gl.getBufferSubData(gl.COPY_READ_BUFFER, 0, s.inlineRead);
                    gl.getBufferSubData(gl.COPY_READ_BUFFER, 0, s.sharedRead);
                    bufferBytes += s.inlineRead.length + s.sharedRead.length;
                    if (i == count - 1)
                        observed.push(s.inlineRead, s.sharedRead, gl.getError());
                }
            }
        }
        return { bytes: queries * 16 + bufferBytes, observed };
    }
};

function churn(gl, version, i) {
    const buffer = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.bufferData(gl.ARRAY_BUFFER, 256, gl.STATIC_DRAW);
    const kinds = [gl.isBuffer(buffer)];
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 4, 4, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    kinds.push(gl.isTexture(texture));
    const framebuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, texture, 0);
    kinds.push(gl.checkFramebufferStatus(gl.FRAMEBUFFER));
    const renderbuffer = gl.createRenderbuffer();
    gl.bindRenderbuffer(gl.RENDERBUFFER, renderbuffer);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.RGBA4, 8, 8);
    kinds.push(gl.getRenderbufferParameter(gl.RENDERBUFFER, gl.RENDERBUFFER_WIDTH));
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.bindRenderbuffer(gl.RENDERBUFFER, null);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    gl.deleteFramebuffer(framebuffer);
    gl.deleteRenderbuffer(renderbuffer);
    gl.deleteTexture(texture);
    gl.deleteBuffer(buffer);
    kinds.push(gl.isBuffer(buffer), gl.isTexture(texture), gl.isFramebuffer(framebuffer), gl.isRenderbuffer(renderbuffer));
    if (version == 'webgl2') {
        const vertexArray = gl.createVertexArray();
        gl.bindVertexArray(vertexArray);
        const sampler = gl.createSampler();
        gl.samplerParameteri(sampler, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
        const query = gl.createQuery();
        const feedback = gl.createTransformFeedback();
        gl.bindTransformFeedback(gl.TRANSFORM_FEEDBACK, feedback);
        gl.bindTransformFeedback(gl.TRANSFORM_FEEDBACK, null);
        gl.bindVertexArray(null);
        kinds.push(gl.isVertexArray(vertexArray), gl.isSampler(sampler), gl.isTransformFeedback(feedback));
        gl.deleteVertexArray(vertexArray);
        gl.deleteSampler(sampler);
        gl.deleteQuery(query);
        gl.deleteTransformFeedback(feedback);
    }
    if ((i & 127) == 0) {
        const { program, vertex, fragment } = compile(gl, flatVertex, flatFragment, { a_pos: 0 });
        gl.useProgram(program);
        kinds.push(gl.getProgramParameter(program, gl.ACTIVE_UNIFORMS));
        gl.useProgram(null);
        gl.deleteProgram(program);
        gl.deleteShader(vertex);
        gl.deleteShader(fragment);
    }
    kinds.push(gl.getError());
    return kinds;
}

shapes.ObjectChurn = {
    setup() { return { contexts: [['webgl', makeContext('webgl', 16)], ['webgl2', makeContext('webgl2', 16)]] }; },
    run(c) {
        const count = 400;
        const observed = [];
        for (const [version, gl] of c.contexts) {
            for (let i = 0; i < count; ++i) {
                const kinds = churn(gl, version, i);
                if (i == count - 1)
                    observed.push(kinds);
            }
            gl.clearColor(0, 0, 0, 1);
            gl.clear(gl.COLOR_BUFFER_BIT);
            observed.push(readBack(gl, 0, 0, 1, 1));
        }
        return { bytes: count * 2 * 1200, observed };
    }
};

shapes.ReadPixels = {
    setup() {
        const gl = makeContext('webgl2', 128);
        gl.enable(gl.SCISSOR_TEST);
        for (let ty = 0; ty < 16; ++ty) {
            for (let tx = 0; tx < 16; ++tx) {
                gl.scissor(tx * 8, ty * 8, 8, 8);
                gl.clearColor(tx / 15, ty / 15, ((tx * ty) % 16) / 15, 1);
                gl.clear(gl.COLOR_BUFFER_BIT);
            }
        }
        gl.disable(gl.SCISSOR_TEST);
        const texture = gl.createTexture();
        gl.bindTexture(gl.TEXTURE_2D, texture);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, 32, 32, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
        const framebuffer = gl.createFramebuffer();
        gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
        gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, texture, 0);
        gl.clearColor(1, 0.5, 0, 1);
        gl.clear(gl.COLOR_BUFFER_BIT);
        gl.bindFramebuffer(gl.FRAMEBUFFER, null);
        const pack = gl.createBuffer();
        gl.bindBuffer(gl.PIXEL_PACK_BUFFER, pack);
        gl.bufferData(gl.PIXEL_PACK_BUFFER, 128 * 128 * 4, gl.STREAM_READ);
        gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
        return { gl, framebuffer, pack, whole: new Uint8Array(128 * 128 * 4), part: new Uint8Array(37 * 29 * 4), edge: new Uint8Array(40 * 40 * 4).fill(0x55),
            fromTexture: new Uint8Array(32 * 32 * 4), packed: new Uint8Array(128 * 128 * 4) };
    },
    run(c) {
        const { gl } = c;
        const count = 40;
        let bytes = 0;
        const observed = [];
        for (let i = 0; i < count; ++i) {
            gl.pixelStorei(gl.PACK_ALIGNMENT, 4);
            gl.readPixels(0, 0, 128, 128, gl.RGBA, gl.UNSIGNED_BYTE, c.whole);
            gl.pixelStorei(gl.PACK_ALIGNMENT, 1);
            gl.readPixels(13, 7, 37, 29, gl.RGBA, gl.UNSIGNED_BYTE, c.part);
            gl.readPixels(-10, 100, 40, 40, gl.RGBA, gl.UNSIGNED_BYTE, c.edge);
            gl.bindFramebuffer(gl.FRAMEBUFFER, c.framebuffer);
            gl.readPixels(0, 0, 32, 32, gl.RGBA, gl.UNSIGNED_BYTE, c.fromTexture);
            gl.bindFramebuffer(gl.FRAMEBUFFER, null);
            gl.bindBuffer(gl.PIXEL_PACK_BUFFER, c.pack);
            gl.readPixels(0, 0, 128, 128, gl.RGBA, gl.UNSIGNED_BYTE, 0);
            gl.getBufferSubData(gl.PIXEL_PACK_BUFFER, 0, c.packed);
            gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
            bytes += 65536 + 4292 + 6400 + 4096 + 65536;
            if (i == count - 1) {
                observed.push(c.whole, c.part, c.edge, c.fromTexture, c.packed, gl.getError());
                gl.readPixels(0, 0, 4, 4, gl.RGBA, gl.UNSIGNED_SHORT_5_6_5, new Uint16Array(16));
                observed.push(gl.getError());
                gl.readPixels(0, 0, 4, 4, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(8));
                observed.push(gl.getError());
            }
        }
        return { bytes, observed };
    }
};

// A run through what the conformance suites do, in their order: attributes and the error queue, invalid arguments of
// every kind, shaders that do not compile, framebuffer completeness, instancing, uniform blocks, transform feedback,
// blits, and a context lost on purpose; on a fresh context of each version in every pass.
function invalidCalls(gl, observed) {
    const errorAfter = (call) => { call(); observed.push(gl.getError()); };
    const buffer = gl.createBuffer();
    errorAfter(() => gl.bindBuffer(0x1234, buffer));
    errorAfter(() => gl.bufferData(gl.ARRAY_BUFFER, 16, gl.STATIC_DRAW)); // no buffer bound
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    errorAfter(() => gl.bufferData(gl.ARRAY_BUFFER, -1, gl.STATIC_DRAW));
    errorAfter(() => gl.bufferData(gl.ARRAY_BUFFER, 16, 0x1234));
    errorAfter(() => gl.bufferSubData(gl.ARRAY_BUFFER, 8, new Uint8Array(64)));
    errorAfter(() => gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 4, 4, 0, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(3))); // no texture bound
    errorAfter(() => gl.drawArrays(gl.TRIANGLES, 0, -1));
    errorAfter(() => gl.drawArrays(0x1234, 0, 3));
    errorAfter(() => gl.enable(0x1234));
    errorAfter(() => gl.vertexAttribPointer(0, 5, gl.FLOAT, false, 0, 0));
    errorAfter(() => gl.vertexAttribPointer(99999, 2, gl.FLOAT, false, 0, 0));
    errorAfter(() => gl.uniform1f(gl.getUniformLocation(gl.createProgram(), 'x'), 1)); // an unlinked program
    errorAfter(() => gl.useProgram(gl.createProgram())); // not linked
    errorAfter(() => gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(3)));
    errorAfter(() => gl.copyTexImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 0, 0, 4, 4, 1));
    errorAfter(() => gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, null, 0));
    errorAfter(() => gl.deleteBuffer(buffer));
    errorAfter(() => gl.bindBuffer(gl.ARRAY_BUFFER, buffer)); // a deleted object is bindable only in the sense that it is an error
    errorAfter(() => gl.getParameter(0x1234));
    observed.push(gl.getShaderPrecisionFormat(gl.FRAGMENT_SHADER, gl.HIGH_FLOAT) !== null);
    const bad = gl.createShader(gl.FRAGMENT_SHADER);
    gl.shaderSource(bad, 'void main() { gl_FragColor = nothing; }');
    gl.compileShader(bad);
    observed.push(gl.getShaderParameter(bad, gl.COMPILE_STATUS), gl.getShaderInfoLog(bad).length > 0, gl.getError());
    const program = gl.createProgram();
    gl.attachShader(program, bad);
    gl.linkProgram(program);
    observed.push(gl.getProgramParameter(program, gl.LINK_STATUS), gl.getError());
}

function framebuffers(gl, observed) {
    const framebuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    observed.push(gl.checkFramebufferStatus(gl.FRAMEBUFFER)); // missing attachment
    const renderbuffer = gl.createRenderbuffer();
    gl.bindRenderbuffer(gl.RENDERBUFFER, renderbuffer);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.RGBA4, 16, 16);
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.RENDERBUFFER, renderbuffer);
    observed.push(gl.checkFramebufferStatus(gl.FRAMEBUFFER));
    gl.clearColor(1, 0, 0, 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    observed.push(readBack(gl, 0, 0, 2, 2), gl.getError());
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, 7, 5, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    gl.generateMipmap(gl.TEXTURE_2D);
    observed.push(gl.getError(), gl.getTexParameter(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER)); // NPOT: an error in WebGL 1, fine in WebGL 2
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, texture, 0);
    observed.push(gl.checkFramebufferStatus(gl.FRAMEBUFFER));
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, renderbuffer); // a colour format as depth
    observed.push(gl.checkFramebufferStatus(gl.FRAMEBUFFER), gl.getError());
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
}

function webgl2Features(gl, observed) {
    const vertex = `#version 300 es
        in vec2 a_pos; in float a_offset; out float v_out;
        void main() { v_out = a_pos.x + a_offset + float(gl_InstanceID); gl_Position = vec4(a_pos * 0.25 + vec2(float(gl_InstanceID) * 0.25 - 0.5, 0.0), 0.0, 1.0); }`;
    const fragment = `#version 300 es
        precision mediump float;
        layout(std140) uniform Block { vec4 color; };
        out vec4 o_color;
        void main() { o_color = color; }`;
    const make = (feedback) => {
        const gl2 = gl;
        const vs = gl2.createShader(gl2.VERTEX_SHADER); gl2.shaderSource(vs, vertex); gl2.compileShader(vs);
        const fs = gl2.createShader(gl2.FRAGMENT_SHADER); gl2.shaderSource(fs, fragment); gl2.compileShader(fs);
        const program = gl2.createProgram();
        gl2.attachShader(program, vs); gl2.attachShader(program, fs);
        gl2.bindAttribLocation(program, 0, 'a_pos'); gl2.bindAttribLocation(program, 1, 'a_offset');
        if (feedback) gl2.transformFeedbackVaryings(program, ['v_out'], gl2.INTERLEAVED_ATTRIBS);
        gl2.linkProgram(program);
        if (!gl2.getProgramParameter(program, gl2.LINK_STATUS)) throw new Error('link: ' + gl2.getProgramInfoLog(program));
        return program;
    };
    const program = make(true);
    gl.useProgram(program);
    const vertexArray = gl.createVertexArray();
    gl.bindVertexArray(vertexArray);
    const positions = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, positions);
    gl.bufferData(gl.ARRAY_BUFFER, quadPositions, gl.STATIC_DRAW);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 0, 0);
    const offsets = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, offsets);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array([1, 2, 3, 4]), gl.STATIC_DRAW);
    gl.enableVertexAttribArray(1);
    gl.vertexAttribPointer(1, 1, gl.FLOAT, false, 0, 0);
    gl.vertexAttribDivisor(1, 0);
    const block = gl.createBuffer();
    gl.bindBuffer(gl.UNIFORM_BUFFER, block);
    gl.bufferData(gl.UNIFORM_BUFFER, new Float32Array([0, 1, 0, 1]), gl.STATIC_DRAW);
    const index = gl.getUniformBlockIndex(program, 'Block');
    gl.uniformBlockBinding(program, index, 2);
    gl.bindBufferBase(gl.UNIFORM_BUFFER, 2, block);
    observed.push(index, gl.getActiveUniformBlockParameter(program, index, gl.UNIFORM_BLOCK_DATA_SIZE), gl.getActiveUniformBlockName(program, index));
    // Transform feedback capture of four instances' outputs, rasteriser discarded.
    const capture = gl.createBuffer();
    gl.bindBuffer(gl.TRANSFORM_FEEDBACK_BUFFER, capture);
    gl.bufferData(gl.TRANSFORM_FEEDBACK_BUFFER, 4 * 4 * 4, gl.STATIC_READ);
    const feedback = gl.createTransformFeedback();
    gl.bindTransformFeedback(gl.TRANSFORM_FEEDBACK, feedback);
    gl.bindBufferBase(gl.TRANSFORM_FEEDBACK_BUFFER, 0, capture);
    gl.enable(gl.RASTERIZER_DISCARD);
    gl.beginTransformFeedback(gl.POINTS);
    gl.drawArraysInstanced(gl.POINTS, 0, 4, 1);
    gl.endTransformFeedback();
    gl.disable(gl.RASTERIZER_DISCARD);
    gl.bindTransformFeedback(gl.TRANSFORM_FEEDBACK, null);
    const captured = new Float32Array(4);
    gl.getBufferSubData(gl.TRANSFORM_FEEDBACK_BUFFER, 0, captured);
    observed.push(captured, gl.getError());
    // Instanced drawing into a multisampled renderbuffer, blitted to a texture.
    const colorBuffer = gl.createRenderbuffer();
    gl.bindRenderbuffer(gl.RENDERBUFFER, colorBuffer);
    gl.renderbufferStorageMultisample(gl.RENDERBUFFER, 4, gl.RGBA8, 16, 16);
    const drawFramebuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, drawFramebuffer);
    gl.framebufferRenderbuffer(gl.DRAW_FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.RENDERBUFFER, colorBuffer);
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, 16, 16, 0, gl.RGBA, gl.UNSIGNED_BYTE, null);
    const readFramebuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.READ_FRAMEBUFFER, readFramebuffer);
    gl.framebufferTexture2D(gl.READ_FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, texture, 0);
    gl.viewport(0, 0, 16, 16);
    gl.clearBufferfv(gl.COLOR, 0, [0, 0, 0, 1]);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, 4);
    observed.push(gl.checkFramebufferStatus(gl.DRAW_FRAMEBUFFER), gl.checkFramebufferStatus(gl.READ_FRAMEBUFFER));
    gl.bindFramebuffer(gl.READ_FRAMEBUFFER, drawFramebuffer);
    gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, readFramebuffer);
    gl.blitFramebuffer(0, 0, 16, 16, 0, 0, 16, 16, gl.COLOR_BUFFER_BIT, gl.NEAREST);
    gl.bindFramebuffer(gl.READ_FRAMEBUFFER, readFramebuffer);
    observed.push(gl.getError(), readBack(gl, 0, 0, 16, 16));
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.bindVertexArray(null);
    // A 2D array texture.
    const layers = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D_ARRAY, layers);
    gl.texImage3D(gl.TEXTURE_2D_ARRAY, 0, gl.RGBA8, 4, 4, 3, 0, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(4 * 4 * 3 * 4).fill(7));
    gl.texSubImage3D(gl.TEXTURE_2D_ARRAY, 0, 0, 0, 1, 2, 2, 1, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(16).fill(9));
    observed.push(gl.getError(), gl.getInternalformatParameter(gl.RENDERBUFFER, gl.RGBA8, gl.SAMPLES).length > 0);
}

function lostContext(type, observed) {
    const gl = makeContext(type, 8);
    const extension = gl.getExtension('WEBGL_lose_context');
    observed.push(extension !== null, gl.isContextLost());
    extension.loseContext();
    observed.push(gl.isContextLost(), gl.getError(), gl.createBuffer(), gl.getParameter(gl.VIEWPORT), gl.isEnabled(gl.BLEND), gl.checkFramebufferStatus(gl.FRAMEBUFFER));
    gl.clear(gl.COLOR_BUFFER_BIT);
    observed.push(gl.getError());
}

shapes.ConformanceMix = {
    setup() { return { }; },
    run(c) {
        const observed = [];
        let calls = 0;
        for (const type of ['webgl', 'webgl2']) {
            const gl = makeContext(type, 32);
            const attributesOut = gl.getContextAttributes();
            observed.push(attributesOut.alpha, attributesOut.antialias, attributesOut.depth, attributesOut.stencil, attributesOut.premultipliedAlpha, attributesOut.preserveDrawingBuffer,
                gl.getError(), gl.isContextLost(), gl.drawingBufferWidth, gl.drawingBufferHeight, gl.getExtension('NOT_AN_EXTENSION'), gl.getSupportedExtensions().includes('WEBGL_lose_context'));
            invalidCalls(gl, observed);
            framebuffers(gl, observed);
            if (type == 'webgl2')
                webgl2Features(gl, observed);
            observed.push(gl.getError());
            gl.getExtension('WEBGL_lose_context').loseContext(); // the page may hold 16 contexts; each pass makes four
            lostContext(type, observed);
            calls += 220;
        }
        return { bytes: calls * 32, observed };
    }
};

function ensure(name) {
    if (!shapes[name])
        throw new Error('no shape ' + name);
    if (!current || current.name != name)
        throw new Error('set up ' + (current ? current.name : 'nothing') + ', not ' + name);
    return current;
}

return {
    setup(name) {
        try {
            if (!shapes[name])
                throw new Error('no shape ' + name);
            current = { name, state: shapes[name].setup() };
            return 'ok';
        } catch (error) {
            return 'error: setup ' + name + ': ' + error + ' ' + (error.stack || '');
        }
    },
    run(name, pass) {
        try {
            const entry = ensure(name);
            const start = performance.now();
            const result = shapes[name].run(entry.state);
            const milliseconds = performance.now() - start;
            const hash = new Hash();
            for (const value of result.observed)
                hash.value(value);
            return milliseconds + '|' + result.bytes + '|' + hash.hex();
        } catch (error) {
            return 'error: ' + name + ' pass ' + pass + ': ' + error + ' ' + (error.stack || '');
        }
    }
};

})();
)WEBGLBENCH"_s;

} // namespace TestWebKitAPI::WebGLBenchInputs
