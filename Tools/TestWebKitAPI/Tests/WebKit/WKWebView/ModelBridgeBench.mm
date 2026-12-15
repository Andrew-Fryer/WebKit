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

// The loads need the backend that loads USD, which only the internal SDK's tree on arm64 has; without it every load fails.
#if ENABLE(GPU_PROCESS_MODEL) && USE(APPLE_INTERNAL_SDK) && CPU(ARM64)

#import "Helpers/PlatformUtilities.h"
#import "Helpers/Test.h"
#import "Helpers/cocoa/HTTPServer.h"
#import "Helpers/cocoa/TestWKWebView.h"
#import "ModelBridgeBenchPage.h"
#import <ImageIO/ImageIO.h>
#import <WebKit/WKPreferencesRefPrivate.h>
#import <WebKit/WKString.h>
#import <WebKit/WKWebViewConfigurationPrivate.h>
#import <WebKit/WKWebViewPrivate.h>
#import <cstdio>
#import <cstdlib>
#import <string>
#import <vector>
#import <wtf/HexNumber.h>
#import <wtf/MonotonicTime.h>
#import <wtf/RetainPtr.h>
#import <wtf/StdLibExtras.h>
#import <wtf/text/MakeString.h>
#import <wtf/text/StringToIntegerConversion.h>

// Measures the <model> element's path from the loader to the GPU process's mesh receivers through the web platform API,
// so that it runs unchanged whatever implements the loader's edge, the web process's model player and proxy, and the
// GPU process's receivers and bridge to the USD backend. A page served from a local HTTP server loads generated USDZ
// files (a USDA stage in a stored zip: meshes of a grid of triangles, GeomSubset parts, a UsdPreviewSurface material or
// a MaterialX node chain, a PNG texture), and each shape times the load or the updates that follow. The loader, the
// backend and the Metal renderer are the same code whatever implements the path between them, so what differs is the work in
// between (the conversions, the IPC types, the receivers' checks), seen through the whole load.
//
// Each test runs one pass and checks the digest against the recorded value. With WEBKIT_RUN_BENCHMARKS=1 it runs a
// second pass and prints
//     <Shape>: <ms> ms <n> MB/s checksum=<digest>
// where ms is the page's time for that pass and MB/s counts the bytes of the USDZ files loaded. The digest is of the
// outcome of each load and the bounding box the web process merged from the meshes it sent; it needs the backend that
// loads USD (the internal SDK's tree), since a tree without it loads nothing and every load fails.

namespace TestWebKitAPI {

using namespace ModelBridgeBenchInputs;

namespace ModelBridgeBench {

struct Shape {
    ASCIILiteral name;
    uint64_t expectedChecksum;
};

// What a USDZ file holds. Meshes are grids (grid x grid cells of two triangles) offset along x, with `parts` GeomSubsets
// that split their faces evenly.
struct ModelSpec {
    unsigned meshes { 1 };
    unsigned grid { 2 };
    unsigned parts { 1 };
    unsigned materialNodes { 0 }; // 0: a UsdPreviewSurface; otherwise a MaterialX chain of this many nodes
    unsigned textureSide { 0 }; // 0: none; otherwise a PNG of this many pixels square on the UsdPreviewSurface
};

static bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && std::string(value) != "0";
}

// MARK: - The USDZ generator.

// Appends a number with four decimals, the one format the generator uses.
static void appendFixed(std::string& out, double value)
{
    char buffer[48];
    SAFE_SPRINTF(std::span { buffer }, "%.4f", value);
    out += buffer;
}

static void appendInt(std::string& out, unsigned value)
{
    out += std::to_string(value);
}

static unsigned hashCell(unsigned x, unsigned y, unsigned salt)
{
    unsigned h = x * 73856093u ^ y * 19349663u ^ salt * 83492791u;
    h ^= h >> 13;
    h *= 0x5bd1e995u;
    h ^= h >> 15;
    return h;
}

static std::string makeStage(const ModelSpec& spec)
{
    std::string usda;
    usda += "#usda 1.0\n(\n    defaultPrim = \"Root\"\n    metersPerUnit = 1\n    upAxis = \"Y\"\n)\n\n";
    usda += "def Xform \"Root\"\n{\n";

    // The material.
    usda += "    def Material \"Mat\"\n    {\n";
    if (spec.materialNodes) {
        usda += "        token outputs:mtlx:surface.connect = </Root/Mat/Surface.outputs:out>\n";
        usda += "        def Shader \"Surface\"\n        {\n";
        usda += "            uniform token info:id = \"ND_realitykit_pbr_surfaceshader\"\n";
        usda += "            color3f inputs:baseColor = (0.8, 0.3, 0.2)\n";
        usda += "            float inputs:roughness.connect = </Root/Mat/N" + std::to_string(spec.materialNodes - 1) + ".outputs:out>\n";
        usda += "            token outputs:out\n        }\n";
        for (unsigned i = 0; i < spec.materialNodes; ++i) {
            usda += "        def Shader \"N" + std::to_string(i) + "\"\n        {\n";
            usda += "            uniform token info:id = \"ND_add_float\"\n";
            if (i)
                usda += "            float inputs:in1.connect = </Root/Mat/N" + std::to_string(i - 1) + ".outputs:out>\n";
            else
                usda += "            float inputs:in1 = 0.25\n";
            usda += "            float inputs:in2 = ";
            appendFixed(usda, 0.001 + (i % 5) * 0.0005);
            usda += "\n            float outputs:out\n        }\n";
        }
    } else {
        usda += "        token outputs:surface.connect = </Root/Mat/PBR.outputs:surface>\n";
        usda += "        def Shader \"PBR\"\n        {\n";
        usda += "            uniform token info:id = \"UsdPreviewSurface\"\n";
        if (spec.textureSide)
            usda += "            color3f inputs:diffuseColor.connect = </Root/Mat/Tex.outputs:rgb>\n";
        else
            usda += "            color3f inputs:diffuseColor = (0.2, 0.5, 0.8)\n";
        usda += "            float inputs:roughness = 0.5\n";
        usda += "            token outputs:surface\n        }\n";
        if (spec.textureSide) {
            usda += "        def Shader \"ST\"\n        {\n";
            usda += "            uniform token info:id = \"UsdPrimvarReader_float2\"\n";
            usda += "            string inputs:varname = \"st\"\n";
            usda += "            float2 outputs:result\n        }\n";
            usda += "        def Shader \"Tex\"\n        {\n";
            usda += "            uniform token info:id = \"UsdUVTexture\"\n";
            usda += "            asset inputs:file = @textures/t.png@\n";
            usda += "            float2 inputs:st.connect = </Root/Mat/ST.outputs:result>\n";
            usda += "            token inputs:sourceColorSpace = \"sRGB\"\n";
            usda += "            float3 outputs:rgb\n        }\n";
        }
    }
    usda += "    }\n";

    unsigned side = spec.grid + 1;
    unsigned faceCount = 2 * spec.grid * spec.grid;
    for (unsigned m = 0; m < spec.meshes; ++m) {
        usda += "    def Mesh \"M" + std::to_string(m) + "\" (\n        prepend apiSchemas = [\"MaterialBindingAPI\"]\n    )\n    {\n";

        usda += "        int[] faceVertexCounts = [";
        for (unsigned f = 0; f < faceCount; ++f)
            usda += f ? ",3" : "3";
        usda += "]\n";

        usda += "        int[] faceVertexIndices = [";
        bool first = true;
        for (unsigned j = 0; j < spec.grid; ++j) {
            for (unsigned i = 0; i < spec.grid; ++i) {
                unsigned v00 = j * side + i, v10 = v00 + 1, v01 = v00 + side, v11 = v01 + 1;
                unsigned triangle[6] = { v00, v10, v11, v00, v11, v01 };
                for (unsigned index : triangle) {
                    if (!first)
                        usda += ",";
                    first = false;
                    appendInt(usda, index);
                }
            }
        }
        usda += "]\n";

        usda += "        rel material:binding = </Root/Mat>\n";

        usda += "        normal3f[] normals = [";
        for (unsigned v = 0; v < side * side; ++v)
            usda += v ? ",(0,0,1)" : "(0,0,1)";
        usda += "] (\n            interpolation = \"vertex\"\n        )\n";

        usda += "        point3f[] points = [";
        for (unsigned j = 0; j < side; ++j) {
            for (unsigned i = 0; i < side; ++i) {
                if (i || j)
                    usda += ",";
                usda += "(";
                appendFixed(usda, (static_cast<double>(i) / spec.grid - 0.5) * 2 + m * 2.5);
                usda += ",";
                appendFixed(usda, (static_cast<double>(j) / spec.grid - 0.5) * 2);
                usda += ",";
                appendFixed(usda, (hashCell(i, j, m) & 1023) / 1023.0 * 0.2);
                usda += ")";
            }
        }
        usda += "]\n";

        usda += "        texCoord2f[] primvars:st = [";
        for (unsigned j = 0; j < side; ++j) {
            for (unsigned i = 0; i < side; ++i) {
                if (i || j)
                    usda += ",";
                usda += "(";
                appendFixed(usda, static_cast<double>(i) / spec.grid);
                usda += ",";
                appendFixed(usda, static_cast<double>(j) / spec.grid);
                usda += ")";
            }
        }
        usda += "] (\n            interpolation = \"vertex\"\n        )\n";
        usda += "        uniform token subdivisionScheme = \"none\"\n";

        for (unsigned p = 0; p < spec.parts; ++p) {
            unsigned begin = static_cast<uint64_t>(p) * faceCount / spec.parts;
            unsigned end = static_cast<uint64_t>(p + 1) * faceCount / spec.parts;
            usda += "        def GeomSubset \"P" + std::to_string(p) + "\"\n        {\n";
            usda += "            uniform token elementType = \"face\"\n";
            usda += "            uniform token familyName = \"materialBind\"\n";
            usda += "            int[] indices = [";
            for (unsigned f = begin; f < end; ++f) {
                if (f != begin)
                    usda += ",";
                appendInt(usda, f);
            }
            usda += "]\n        }\n";
        }
        usda += "    }\n";
    }
    usda += "}\n";
    return usda;
}

static RetainPtr<NSData> makePNG(unsigned side)
{
    std::vector<uint8_t> pixels(static_cast<size_t>(side) * side * 4);
    uint32_t state = 0x2545f491u;
    for (size_t i = 0; i < pixels.size(); i += 4) {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        pixels[i] = state & 0xff;
        pixels[i + 1] = (state >> 8) & 0xff;
        pixels[i + 2] = (state >> 16) & 0xff;
        pixels[i + 3] = 255;
    }
    RetainPtr provider = adoptCF(CGDataProviderCreateWithData(nullptr, pixels.data(), pixels.size(), nullptr));
    RetainPtr colorSpace = adoptCF(CGColorSpaceCreateWithName(kCGColorSpaceSRGB));
    RetainPtr image = adoptCF(CGImageCreate(side, side, 8, 32, side * 4, colorSpace.get(), static_cast<CGBitmapInfo>(kCGImageAlphaPremultipliedLast), provider.get(), nullptr, false, kCGRenderingIntentDefault));
    RetainPtr data = adoptNS([[NSMutableData alloc] init]);
    RetainPtr destination = adoptCF(CGImageDestinationCreateWithData((CFMutableDataRef)data.get(), CFSTR("public.png"), 1, nullptr));
    CGImageDestinationAddImage(destination.get(), image.get(), nullptr);
    CGImageDestinationFinalize(destination.get());
    return data;
}

static uint32_t crc32Of(const uint8_t* bytes, size_t length)
{
    static uint32_t table[256];
    static bool tableReady = false;
    if (!tableReady) {
        for (uint32_t n = 0; n < 256; ++n) {
            uint32_t c = n;
            for (int k = 0; k < 8; ++k)
                c = c & 1 ? (c >> 1) ^ 0xedb88320u : c >> 1;
            table[n] = c;
        }
        tableReady = true;
    }
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < length; ++i)
        crc = (crc >> 8) ^ table[(crc ^ bytes[i]) & 0xff];
    return crc ^ 0xffffffffu;
}

static void put16(std::vector<uint8_t>& out, uint16_t value)
{
    out.push_back(value & 0xff);
    out.push_back(value >> 8);
}

static void put32(std::vector<uint8_t>& out, uint32_t value)
{
    put16(out, value & 0xffff);
    put16(out, value >> 16);
}

struct ZipEntry {
    std::string name;
    std::vector<uint8_t> data;
    uint32_t crc { 0 };
    uint32_t offset { 0 };
};

// A USDZ archive: stored (uncompressed) entries, each file's data starting at a 64-byte boundary.
static std::vector<uint8_t> makeUSDZ(std::vector<ZipEntry>&& entries)
{
    std::vector<uint8_t> out;
    for (auto& entry : entries) {
        entry.crc = crc32Of(entry.data.data(), entry.data.size());
        entry.offset = static_cast<uint32_t>(out.size());
        size_t padding = (64 - (out.size() + 30 + entry.name.size()) % 64) % 64;
        if (padding && padding < 4)
            padding += 64;
        put32(out, 0x04034b50);
        put16(out, 20);
        put16(out, 0);
        put16(out, 0);
        put16(out, 0);
        put16(out, 0x21);
        put32(out, entry.crc);
        put32(out, static_cast<uint32_t>(entry.data.size()));
        put32(out, static_cast<uint32_t>(entry.data.size()));
        put16(out, static_cast<uint16_t>(entry.name.size()));
        put16(out, static_cast<uint16_t>(padding));
        out.insert(out.end(), entry.name.begin(), entry.name.end());
        if (padding) {
            put16(out, 0x1986);
            put16(out, static_cast<uint16_t>(padding - 4));
            out.insert(out.end(), padding - 4, 0);
        }
        out.insert(out.end(), entry.data.begin(), entry.data.end());
    }
    size_t directoryStart = out.size();
    for (auto& entry : entries) {
        put32(out, 0x02014b50);
        put16(out, 20);
        put16(out, 20);
        put16(out, 0);
        put16(out, 0);
        put16(out, 0);
        put16(out, 0x21);
        put32(out, entry.crc);
        put32(out, static_cast<uint32_t>(entry.data.size()));
        put32(out, static_cast<uint32_t>(entry.data.size()));
        put16(out, static_cast<uint16_t>(entry.name.size()));
        put16(out, 0);
        put16(out, 0);
        put16(out, 0);
        put16(out, 0);
        put32(out, 0);
        put32(out, entry.offset);
        out.insert(out.end(), entry.name.begin(), entry.name.end());
    }
    uint32_t directorySize = static_cast<uint32_t>(out.size() - directoryStart);
    put32(out, 0x06054b50);
    put16(out, 0);
    put16(out, 0);
    put16(out, static_cast<uint16_t>(entries.size()));
    put16(out, static_cast<uint16_t>(entries.size()));
    put32(out, directorySize);
    put32(out, static_cast<uint32_t>(directoryStart));
    put16(out, 0);
    return out;
}

static RetainPtr<NSData> makeModel(const ModelSpec& spec)
{
    std::vector<ZipEntry> entries;
    std::string stage = makeStage(spec);
    entries.push_back({ "model.usda", std::vector<uint8_t>(stage.begin(), stage.end()), 0, 0 });
    if (spec.textureSide) {
        RetainPtr png = makePNG(spec.textureSide);
        auto* bytes = static_cast<const uint8_t*>([png bytes]);
        entries.push_back({ "textures/t.png", std::vector<uint8_t>(bytes, bytes + [png length]), 0, 0 });
    }
    auto archive = makeUSDZ(WTF::move(entries));
    return adoptNS([[NSData alloc] initWithBytes:archive.data() length:archive.size()]);
}

// The files a shape loads: /models.usdz, and /models2.usdz for the shape that alternates.
struct ShapeFiles {
    ModelSpec first;
    std::optional<ModelSpec> second;
};

static ShapeFiles filesFor(ASCIILiteral name)
{
    auto is = [&](ASCIILiteral other) {
        return name == other;
    };
    if (is("UpdateModelChecks"_s))
        return { { .meshes = 64, .grid = 6, .parts = 8 }, std::nullopt };
    if (is("UpdateMeshConvert"_s))
        return { { .meshes = 1, .grid = 180, .parts = 64 }, std::nullopt }; // 181 x 181 vertices of 32 bytes: about 1 MB.
    if (is("MaterialGraphConvert"_s))
        return { { .meshes = 1, .grid = 4, .parts = 1, .materialNodes = 200 }, std::nullopt };
    if (is("TextureUpdate"_s))
        return { { .meshes = 1, .grid = 4, .parts = 1, .textureSide = 724 }, std::nullopt }; // 724 x 724 x 4 bytes: about 2 MB.
    if (is("LoaderToProxy"_s))
        return { { .meshes = 16, .grid = 24, .parts = 4, .textureSide = 128 }, std::nullopt };
    if (is("ReloadState"_s))
        return { { .meshes = 8, .grid = 8, .parts = 4 }, ModelSpec { .meshes = 6, .grid = 10, .parts = 3 } };
    // RenderDispatch, CreateModelBacking and BackingLimits: one small model.
    return { { .meshes = 1, .grid = 2, .parts = 1 }, std::nullopt };
}

// MARK: - The page and its web view.

static HTTPServer::ResponseMap pageResponses(ASCIILiteral shape)
{
    auto files = filesFor(shape);
    Vector<WTF::KeyValuePair<String, String>> headers { { "Content-Type"_s, "model/vnd.usdz+zip"_s }, { "Cache-Control"_s, "no-store"_s } };
    HTTPServer::ResponseMap responses;
    responses.add("/"_s, HTTPResponse(makeString("<!DOCTYPE html><body><script>"_s, pageScript, "</script>"_s)));
    responses.add("/models.usdz"_s, HTTPResponse(Vector<WTF::KeyValuePair<String, String>> { headers }, makeModel(files.first).get()));
    if (files.second)
        responses.add("/models2.usdz"_s, HTTPResponse(Vector<WTF::KeyValuePair<String, String>> { headers }, makeModel(*files.second).get()));
    return responses;
}

// The page's web view, with the <model> element on (it is on by default where the GPU process hosts models, but the
// preference is not left to the default).
class Fixture {
public:
    explicit Fixture(ASCIILiteral shape)
        : m_server(pageResponses(shape))
    {
        RetainPtr configuration = adoptNS([[WKWebViewConfiguration alloc] init]);
        WKPreferencesSetBoolValueForKeyForTesting((__bridge WKPreferencesRef)[configuration preferences], true, WKStringCreateWithUTF8CString("ModelElementEnabled"));
        m_webView = adoptNS([[TestWKWebView alloc] initWithFrame:NSMakeRect(0, 0, 400, 300) configuration:configuration.get()]);
        [m_webView synchronouslyLoadRequest:m_server.request()];
    }

    // The page's reply to the script: { ms, bytes, checksum, note }, or nil with the error printed. A caller that
    // expects the web process to fail passes expectSuccess false.
    NSDictionary *call(NSString *script, NSDictionary *arguments, bool expectSuccess = true)
    {
        NSError *error = nil;
        id result = [m_webView objectByCallingAsyncFunction:script withArguments:arguments error:&error];
        if (expectSuccess) {
            EXPECT_NULL(error);
            if (error)
                SAFE_PRINTF("script failed: %s\n", makeUTF8CString(String { error.userInfo[@"WKJavaScriptExceptionMessage"] ?: error.localizedDescription }));
        }
        return [result isKindOfClass:NSDictionary.class] ? (NSDictionary *)result : nil;
    }

private:
    HTTPServer m_server;
    RetainPtr<TestWKWebView> m_webView;
};

constexpr unsigned modelWidth = 400;
constexpr unsigned modelHeight = 300;

static NSDictionary *passArguments(const char* name, unsigned pass)
{
    return @{ @"name": @(name), @"pass": @(pass), @"width": @(modelWidth), @"height": @(modelHeight) };
}

static void runPass(Fixture& fixture, const Shape& shape, unsigned pass, double* milliseconds, double* bytes, String* checksum, String* noteText)
{
    NSDictionary *reply = fixture.call(@"return await bench.run(name, pass, width, height)", passArguments(shape.name.characters(), pass));
    EXPECT_NOT_NULL(reply);
    if (!reply)
        return;
    *milliseconds += [reply[@"ms"] doubleValue];
    *bytes += [reply[@"bytes"] doubleValue];
    *checksum = String { (NSString *)reply[@"checksum"] };
    if (NSString *note = reply[@"note"])
        *noteText = String { note };
    if (!pass) {
        // Evidence that the loads reached the GPU process: the last model's state and the bounding box the web process merged.
        NSString *last = reply[@"last"];
        SAFE_PRINTF("%s last load: %s\n", shape.name, makeUTF8CString(String { last }));
    }
}

static void runShape(const Shape& shape)
{
    Fixture fixture(shape.name);
    EXPECT_NOT_NULL(fixture.call(@"await bench.setup(name); return { ok: true }", @{ @"name": @(shape.name.characters()) }));

    double firstMilliseconds = 0;
    double firstBytes = 0;
    String checksum;
    String firstNote;
    runPass(fixture, shape, 0, &firstMilliseconds, &firstBytes, &checksum, &firstNote);
    if (firstNote.length())
        SAFE_PRINTF("%s note: %s\n", shape.name, makeUTF8CString(firstNote));
    uint64_t digest = parseInteger<uint64_t>(checksum, 16).value_or(0);

    // The 16,384 limit's other side: a backing 16,385 pixels wide. The GPU process refuses the message, so the model
    // never becomes ready (or the web process is ended); either way the load does not succeed.
    if (shape.name == "BackingLimits"_s) {
        Fixture overFixture(shape.name);
        overFixture.call(@"await bench.setup(name); return { ok: true }", @{ @"name": @(shape.name.characters()) }, false);
        NSDictionary *reply = overFixture.call(@"return await bench.run(name, pass, width, height)", passArguments("BackingLimitsOver", 0), false);
        bool rejected = !reply || [reply[@"note"] length];
        SAFE_PRINTF("BackingLimits over the limit: %s\n", rejected ? "rejected"_s : "accepted"_s);
        EXPECT_TRUE(rejected);
        digest ^= rejected ? 0x5a5a : 0xa5a5;
    }

    EXPECT_EQ(digest, shape.expectedChecksum);

    double milliseconds = firstMilliseconds;
    double bytes = firstBytes;
    if (runsBenchmarks()) {
        auto wallStart = MonotonicTime::now();
        milliseconds = 0;
        bytes = 0;
        String passChecksum;
        String passNote;
        runPass(fixture, shape, 1, &milliseconds, &bytes, &passChecksum, &passNote);
        if (passChecksum != checksum)
            SAFE_PRINTF("%s pass 1 differs from the first; its note: %s; the first pass's note: %s\n", shape.name, makeUTF8CString(passNote), makeUTF8CString(firstNote));
        // Both passes end in the same state, so the second has the first one's digest.
        EXPECT_WK_STREQ(checksum, passChecksum);
        SAFE_PRINTF("%s wall: %.0f ms for the second pass\n", shape.name, (MonotonicTime::now() - wallStart).milliseconds());
    }
    SAFE_PRINTF("%s: %.1f ms %.3f MB/s checksum=%s\n", shape.name, milliseconds, milliseconds ? bytes / (milliseconds * 1000) : 0.0, makeUTF8CString(shape.name == "BackingLimits"_s ? makeString(hex(digest, 16, Lowercase)) : checksum));
    fflush(stdout);
}

} // namespace ModelBridgeBench

using namespace ModelBridgeBench;

// UpdateModelChecks: one model of 64 meshes with 8 parts each, so that the loader's mesh update carries a batch of 64
// descriptors through the receiver's geometry checks (the web process's conversion, the stream, isValidGeometry per
// update, the bookkeeping of descriptors, then the bridge to the backend).
TEST(ModelBridgeBench, UpdateModelChecks)
{
    runShape({ "UpdateModelChecks"_s, 0xc68200f04b3c1691 });
}

// UpdateMeshConvert: one mesh of 32,761 vertices (about 1 MB of vertex data) with 64 parts and 64,800 faces, through the
// conversion into the backend's inputs.
TEST(ModelBridgeBench, UpdateMeshConvert)
{
    runShape({ "UpdateMeshConvert"_s, 0xc8f3b5ac20cbd4d0 });
}

// MaterialGraphConvert: one material of a 200-node MaterialX chain, through the material graph's conversions
// (the loader's graph to the IPC type, and the receiver's to the backend's).
TEST(ModelBridgeBench, MaterialGraphConvert)
{
    runShape({ "MaterialGraphConvert"_s, 0xf12fa9c0bd289756 });
}

// TextureUpdate: one 724 x 724 RGBA texture (about 2 MB) on the material, through the texture update.
TEST(ModelBridgeBench, TextureUpdate)
{
    runShape({ "TextureUpdate"_s, 0xf12fa9c0bd289756 });
}

// RenderDispatch: 60 frames, each a transform change and a render request with its reply, on a loaded tiny model. Frame
// pacing bounds the time; the shape shows the cost of render's call and reply through the work it adds to a frame.
TEST(ModelBridgeBench, RenderDispatch)
{
    runShape({ "RenderDispatch"_s, 0xddd4b32a581da879 });
}

// LoaderToProxy: a mixed model (16 meshes of 625 vertices with 4 parts each, a UsdPreviewSurface material and a 128 x 128
// texture), the loader's whole output to the proxy's messages.
TEST(ModelBridgeBench, LoaderToProxy)
{
    runShape({ "LoaderToProxy"_s, 0x401cda1829cb0374 });
}

// CreateModelBacking: a new <model> element on a tiny model, 8 times a pass, each creating the
// GPU process's mesh and its two render buffers and each removal dropping them.
TEST(ModelBridgeBench, CreateModelBacking)
{
    runShape({ "CreateModelBacking"_s, 0xf875168423aa9055 });
}

// ReloadState: one element whose source alternates between two models of different geometry, 6 loads a pass, so that
// the GPU process keeps and forgets mesh descriptors across updates and removals (state across calls).
TEST(ModelBridgeBench, ReloadState)
{
    runShape({ "ReloadState"_s, 0xcfab6298b760c274 });
}

// BackingLimits: a backing exactly 16,384 pixels wide loads, and one 16,385 wide is refused by the GPU process (the
// texture dimension limit of createModelBacking). The digest folds in whether the wider one was refused.
TEST(ModelBridgeBench, BackingLimits)
{
    runShape({ "BackingLimits"_s, 0xf12fa9c0bd28cd0c });
}

} // namespace TestWebKitAPI

#endif // ENABLE(GPU_PROCESS_MODEL) && USE(APPLE_INTERNAL_SDK) && CPU(ARM64)
