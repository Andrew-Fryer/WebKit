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

#include "config.h"
#include "TestPageHarness.h"

#include <WebCore/CSSPropertyNames.h>
#include <WebCore/CSSValueKeywords.h>
#include <WebCore/ContainerNodeInlines.h>
#include <WebCore/Document.h>
#include <WebCore/DocumentView.h>
#include <WebCore/Element.h>
#include <WebCore/ExceptionOr.h>
#include <WebCore/FloatPoint.h>
#include <WebCore/FloatQuad.h>
#include <WebCore/FloatRect.h>
#include <WebCore/HTMLDivElement.h>
#include <WebCore/HitTestRequest.h>
#include <WebCore/HitTestResult.h>
#include <WebCore/IntPoint.h>
#include <WebCore/IntRect.h>
#include <WebCore/LayoutRect.h>
#include <WebCore/LayoutRoundedRect.h>
#include <WebCore/LayoutUnit.h>
#include <WebCore/LocalFrameView.h>
#include <WebCore/RenderBlock.h>
#include <WebCore/RenderBox.h>
#include <WebCore/RenderBoxModelObject.h>
#include <WebCore/RenderElement.h>
#include <WebCore/RenderLayerModelObject.h>
#include <WebCore/RenderObject.h>
#include <WebCore/RenderTreeAsText.h>
#include <WebCore/RenderView.h>
#include <WebCore/Settings.h>
#include <WebCore/StyledElement.h>
#include <bit>
#include <cstdio>
#include <cstdlib>
#include <wtf/HashMap.h>
#include <wtf/MonotonicTime.h>
#include <wtf/StdLibExtras.h>
#include <wtf/Vector.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>

// A benchmark of WebCore's core renderer geometry spine (RenderObject, RenderElement, RenderLayerModelObject,
// RenderBoxModelObject, RenderBox, RenderView) and RenderLayer satellites (RenderGeometryMap, RenderTreeAsText,
// RenderMarquee, RenderReplica).
//
// Every shape calls exported production WebCore entry points on laid-out DOM scenes so one TestWebKitAPI binary
// measures any build of WebCore.
//
// Each TEST runs one pass and compares its checksum with the recorded value. With WEBKIT_RUN_BENCHMARKS=1
// in the environment it runs a fixed number of passes (calibrated to at least a second on C++ so process
// cycles compare identically across builds) and prints
//     <Shape>: <ms> ms <n> MB/s checksum=<digest of the first pass>
// where the rate counts nominal bytes processed per operation/character so shapes report comparable throughput.

namespace TestWebKitAPI {

using namespace WebCore;

namespace {

class BenchRng {
public:
    explicit BenchRng(uint64_t seed)
        : m_state(seed)
    {
    }

    uint32_t next()
    {
        m_state = m_state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<uint32_t>(m_state >> 33);
    }

    unsigned below(unsigned limit) { return next() % limit; }
    int between(int low, int high) { return low + static_cast<int>(below(static_cast<unsigned>(high - low + 1))); }

private:
    uint64_t m_state;
};

class BenchDigest {
public:
    void mix(uint64_t value)
    {
        for (unsigned i = 0; i < 8; ++i) {
            m_value ^= (value >> (i * 8)) & 0xff;
            m_value *= 0x100000001b3ULL;
        }
    }

    void mixFloat(float value)
    {
        float normalized = value == 0.0f ? 0.0f : value;
        mix(std::bit_cast<uint32_t>(normalized));
    }

    void mixLayoutUnit(LayoutUnit value)
    {
        mix(static_cast<uint32_t>(value.rawValue()));
    }

    void mixIntRect(const IntRect& rect)
    {
        mix(static_cast<uint32_t>(rect.x()));
        mix(static_cast<uint32_t>(rect.y()));
        mix(static_cast<uint32_t>(rect.width()));
        mix(static_cast<uint32_t>(rect.height()));
    }

    void mixLayoutPoint(const LayoutPoint& point)
    {
        mixLayoutUnit(point.x());
        mixLayoutUnit(point.y());
    }

    void mixLayoutSize(const LayoutSize& size)
    {
        mixLayoutUnit(size.width());
        mixLayoutUnit(size.height());
    }

    void mixLayoutRect(const LayoutRect& rect)
    {
        mixLayoutUnit(rect.x());
        mixLayoutUnit(rect.y());
        mixLayoutUnit(rect.width());
        mixLayoutUnit(rect.height());
    }

    void mixFloatPoint(const FloatPoint& point)
    {
        mixFloat(point.x());
        mixFloat(point.y());
    }

    void mixFloatRect(const FloatRect& rect)
    {
        mixFloat(rect.x());
        mixFloat(rect.y());
        mixFloat(rect.width());
        mixFloat(rect.height());
    }

    void mixFloatQuad(const FloatQuad& quad)
    {
        mixFloatPoint(quad.p1());
        mixFloatPoint(quad.p2());
        mixFloatPoint(quad.p3());
        mixFloatPoint(quad.p4());
    }

    void mixRadii(const LayoutRoundedRectRadii& radii)
    {
        mixLayoutSize(radii.topLeft());
        mixLayoutSize(radii.topRight());
        mixLayoutSize(radii.bottomLeft());
        mixLayoutSize(radii.bottomRight());
    }

    void mixString(const String& text)
    {
        mix(text.length());
        for (unsigned i = 0; i < text.length(); ++i)
            mix(text[i]);
    }

    uint64_t value() const { return m_value; }

private:
    uint64_t m_value { 0xcbf29ce484222325ULL };
};

struct PassResult {
    uint64_t checksum { 0 };
    uint64_t bytes { 0 };
};

class BoxMarkupBuilder {
public:
    explicit BoxMarkupBuilder(uint64_t seed)
        : m_rng(seed)
    {
    }

    BenchRng& rng() { return m_rng; }
    unsigned count() const { return m_count; }

    String markup(ASCIILiteral extraStyle = ""_s)
    {
        return makeString(
            "<!DOCTYPE html><html><head><style>html, body { margin: 0; padding: 0; } "_s,
            extraStyle,
            "</style></head><body>"_s,
            m_body.toString(),
            "</body></html>"_s);
    }

    template<typename Style>
    unsigned open(Style style)
    {
        unsigned id = m_count++;
        m_body.append("<div id=\"b"_s, id, "\" style=\""_s, style, "\">"_s);
        return id;
    }

    template<typename Style>
    unsigned openTag(ASCIILiteral tag, ASCIILiteral attributes, Style style)
    {
        unsigned id = m_count++;
        m_body.append("<"_s, tag, " id=\"b"_s, id, "\""_s);
        if (!attributes.isEmpty())
            m_body.append(" "_s, attributes);
        m_body.append(" style=\""_s, style, "\">"_s);
        return id;
    }

    void text(ASCIILiteral content) { m_body.append(content); }
    void close() { m_body.append("</div>"_s); }
    void closeTag(ASCIILiteral tag) { m_body.append("</"_s, tag, ">"_s); }

    template<typename Style>
    unsigned leaf(Style style, ASCIILiteral content = ""_s)
    {
        unsigned id = open(style);
        if (!content.isEmpty())
            m_body.append(content);
        close();
        return id;
    }

private:
    BenchRng m_rng;
    unsigned m_count { 0 };
    StringBuilder m_body;
};

class BoxScene {
public:
    BoxScene(const String& html, unsigned elementCount, TestPageOptions options = { })
        : m_harness(TestPageHarness::create(WTF::move(options)))
    {
        m_harness.loadHTML(html);
        m_elements.reserveInitialCapacity(elementCount);
        for (unsigned i = 0; i < elementCount; ++i) {
            RefPtr element = m_harness.getElementById(makeString("b"_s, i));
            RELEASE_ASSERT(element);
            m_elementIds.add(element.get(), i);
            m_elements.append(element.releaseNonNull());
        }
        document().updateLayout();
        rebuildRendererIndex();
    }

    Document& document() { return m_harness.document(); }
    LocalFrame& frame() { return m_harness.frame(); }
    LocalFrameView& frameView()
    {
        LocalFrameView* view = frame().view();
        RELEASE_ASSERT(view);
        return *view;
    }

    RenderView& renderView()
    {
        RenderView* view = document().renderView();
        RELEASE_ASSERT(view);
        return *view;
    }

    Element& element(unsigned id) { return m_elements[id].get(); }
    StyledElement& styled(unsigned id) { return downcast<StyledElement>(m_elements[id]); }

    unsigned idOf(const Element* element) const
    {
        if (!element)
            return 0;
        auto it = m_elementIds.find(element);
        return it == m_elementIds.end() ? 0 : 1 + it->value;
    }

    unsigned rendererIdOf(const RenderObject* renderer) const
    {
        if (!renderer)
            return 0;
        auto it = m_rendererIds.find(renderer);
        return it == m_rendererIds.end() ? 0 : 1 + it->value;
    }

    RenderBox* boxOf(unsigned id)
    {
        return dynamicDowncast<RenderBox>(element(id).renderer());
    }

    RenderLayerModelObject* layerModelOf(unsigned id)
    {
        return dynamicDowncast<RenderLayerModelObject>(element(id).renderer());
    }

    void rebuildRendererIndex()
    {
        m_rendererIds.clear();
        for (unsigned i = 0; i < m_elements.size(); ++i) {
            if (auto* renderer = m_elements[i]->renderer())
                m_rendererIds.add(renderer, i);
        }
        m_rendererIds.add(&renderView(), static_cast<unsigned>(m_elements.size()) + 1);
    }

    void relayout() { document().updateLayout(); }

private:
    TestPageHarness m_harness;
    Vector<Ref<Element>> m_elements;
    HashMap<const Element*, unsigned> m_elementIds;
    HashMap<const RenderObject*, unsigned> m_rendererIds;
};

bool benchmarksEnabled()
{
    const char* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && *value != '0';
}

// Keeps the optimizer from dropping repeated passes under WEBKIT_RUN_BENCHMARKS=1.
volatile uint64_t geometryBenchmarkSink = 0;

template<typename Pass>
void runShape(ASCIILiteral name, uint64_t expectedChecksum, uint64_t minBytes, unsigned benchmarkPasses, Pass&& pass)
{
    MonotonicTime start = MonotonicTime::now();
    PassResult first = pass();
    uint64_t totalBytes = first.bytes;
    if (benchmarksEnabled()) {
        for (unsigned i = 1; i < benchmarkPasses; ++i) {
            PassResult next = pass();
            geometryBenchmarkSink = next.checksum;
            totalBytes += next.bytes;
        }
    }
    Seconds elapsed = MonotonicTime::now() - start;
    double megabytes = static_cast<double>(totalBytes) / 1e6;
    double rate = elapsed.seconds() > 0 ? megabytes / elapsed.seconds() : 0.0;
    SAFE_PRINTF("%s: %.1f ms %.2f MB/s checksum=%016llx\n", name, elapsed.milliseconds(), rate, static_cast<unsigned long long>(first.checksum));
    fflush(stdout);
    if (minBytes)
        EXPECT_GE(first.bytes, minBytes);
    if (!benchmarksEnabled())
        EXPECT_EQ(first.checksum, expectedChecksum);
}

// Nominal bytes per geometry query so MB/s stays on a readable scale across shapes.
constexpr uint64_t kBytesPerBoxQuery = 64;
constexpr uint64_t kBytesPerHitTest = 128;

} // namespace

// Empty test to measure process start-up cost.
TEST(RenderBoxGeometryBench, StartUp)
{
}

// Deep chains and wide groups of relative, absolute, fixed, scrolled, and transformed boxes:
// exercises RenderObject::localToAbsolute, localToContainerPoint, localToContainerQuad,
// absoluteBoundingBoxRect, RenderBox::absoluteContentQuad, and containingBlock.
TEST(RenderBoxGeometryBench, LocalToAbsoluteWalk)
{
    constexpr uint64_t expectedChecksum = 0xfd8a23be8ef367fdULL;
    BoxMarkupBuilder builder(101);
    Vector<unsigned> leaves;

    unsigned root = builder.open("position:relative;width:780px;height:580px;border:2px solid #000;padding:4px;"_s);

    // 20 deep chains of depth 18 mixing relative, transformed, scrolled, and absolute ancestors.
    for (unsigned chain = 0; chain < 20; ++chain) {
        unsigned depth = 18;
        for (unsigned level = 0; level < depth; ++level) {
            int dx = builder.rng().between(-4, 12);
            int dy = builder.rng().between(-2, 8);
            unsigned id = 0;
            switch ((chain + level) % 5) {
            case 0:
                id = builder.open(makeString("position:relative;left:"_s, dx, "px;top:"_s, dy, "px;padding:2px;border:1px solid #333;"_s));
                break;
            case 1:
                id = builder.open(makeString("transform:translate("_s, dx, "px,"_s, dy, "px) rotate("_s, (level % 3) - 1, "deg);padding:1px;"_s));
                break;
            case 2:
                id = builder.open("overflow:auto;width:320px;height:140px;padding:3px;border:1px solid #666;"_s);
                break;
            case 3:
                id = builder.open(makeString("position:absolute;left:"_s, 10 + dx, "px;top:"_s, 10 + dy, "px;width:240px;height:120px;"_s));
                break;
            default:
                id = builder.open(makeString("margin-left:"_s, dx, "px;margin-top:2px;padding:2px;"_s));
                break;
            }
            leaves.append(id);
        }
        // Wide leaf cluster at the bottom of each chain.
        for (unsigned k = 0; k < 20; ++k) {
            int lx = builder.rng().between(0, 180);
            int ly = builder.rng().between(0, 90);
            leaves.append(builder.leaf(makeString("position:absolute;left:"_s, lx, "px;top:"_s, ly, "px;width:16px;height:12px;border:1px solid #999;padding:1px;"_s)));
        }
        for (unsigned level = 0; level < depth; ++level)
            builder.close();
    }
    leaves.append(builder.leaf("position:fixed;left:40px;top:30px;width:80px;height:24px;transform:scale(1.25);"_s));
    builder.close();

    BoxScene scene(builder.markup(), builder.count());
    Vector<RenderBox*> boxes;
    boxes.reserveInitialCapacity(leaves.size());
    for (unsigned id : leaves) {
        if (auto* box = scene.boxOf(id))
            boxes.append(box);
    }
    RenderLayerModelObject* rootContainer = scene.layerModelOf(root);
    RELEASE_ASSERT(rootContainer);

    runShape("LocalToAbsoluteWalk"_s, expectedChecksum, boxes.size() * kBytesPerBoxQuery, 120, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        const FloatPoint samplePoint(3.5f, 7.25f);
        const FloatQuad sampleQuad(FloatRect(1.0f, 2.0f, 12.0f, 8.0f));
        for (unsigned round = 0; round < 4; ++round) {
            for (auto* box : boxes) {
                bool wasFixedTransform = false;
                bool wasFixedPlain = false;
                bool wasFixedContainer = false;
                bool wasFixedBounds = false;
                digest.mixFloatPoint(box->localToAbsolute(samplePoint, MapCoordinatesMode::UseTransforms, &wasFixedTransform));
                digest.mixFloatPoint(box->localToAbsolute(samplePoint, { }, &wasFixedPlain));
                digest.mixFloatPoint(box->localToContainerPoint(samplePoint, rootContainer, MapCoordinatesMode::UseTransforms, &wasFixedContainer));
                digest.mixFloatQuad(box->localToContainerQuad(sampleQuad, rootContainer, MapCoordinatesMode::UseTransforms, &wasFixedContainer));
                digest.mixIntRect(box->absoluteBoundingBoxRect(true, &wasFixedBounds));
                digest.mixFloatQuad(box->absoluteContentQuad());
                digest.mix(scene.rendererIdOf(box->containingBlock()));
                digest.mix(wasFixedTransform | (wasFixedPlain << 1) | (wasFixedContainer << 2) | (wasFixedBounds << 3));
                bytes += kBytesPerBoxQuery * 6;
            }
        }
        return PassResult { digest.value(), bytes };
    });
}

// Composited page with viewport-constrained (fixed), sticky, transformed, clipped, and scrolled layers:
// exercises RenderGeometryMap push/map/pop walks through RenderLayerCompositor::updateCompositingLayers
// (triggered by frame scrolling and composited transform updates).
TEST(RenderBoxGeometryBench, RenderGeometryMapWalk)
{
    constexpr uint64_t expectedChecksum = 0x2dabeb9c6d995d08ULL;
    BoxMarkupBuilder builder(102);
    Vector<unsigned> animatedIds;
    Vector<unsigned> probeIds;

    builder.open("position:relative;width:780px;height:2400px;"_s);
    // Viewport-constrained fixed layer ensures LocalFrameView::updateCompositingLayersAfterScrolling runs OnScroll traversal.
    probeIds.append(builder.leaf("position:fixed;left:12px;top:12px;width:160px;height:36px;transform:translateZ(0);z-index:10;"_s));

    // Shallow composited groups (depth <= 32, within RenderGeometryMap's 32-step inline buffer).
    for (unsigned group = 0; group < 36; ++group) {
        unsigned outer = builder.open(makeString(
            "position:relative;overflow:hidden;width:720px;height:56px;margin:8px;transform:translate3d("_s,
            (group % 5) * 3, "px,0,0);will-change:transform;"_s));
        if (!(group % 3))
            animatedIds.append(outer);
        probeIds.append(outer);

        for (unsigned depth = 0; depth < 4; ++depth) {
            unsigned nested = builder.open(makeString(
                "position:relative;left:"_s, 6 + depth * 4, "px;top:2px;transform:translateX("_s,
                2 * depth, "px) scale(0.98);opacity:0.95;"_s));
            probeIds.append(nested);
        }
        for (unsigned child = 0; child < 6; ++child) {
            unsigned leaf = builder.leaf(makeString(
                "position:absolute;left:"_s, 20 + child * 90, "px;top:6px;width:70px;height:28px;transform:translateZ(0) rotate("_s,
                static_cast<int>(child % 3) - 1, "deg);"_s));
            probeIds.append(leaf);
        }
        for (unsigned depth = 0; depth < 4; ++depth)
            builder.close();
        builder.close();
    }

    // Deep composited chain (depth 38 > 32, overflowing RenderGeometryMap's 32-step inline buffer).
    constexpr unsigned deepChainDepth = 38;
    for (unsigned depth = 0; depth < deepChainDepth; ++depth) {
        unsigned nested = builder.open(makeString(
            "position:relative;left:2px;top:1px;overflow:hidden;transform:translate3d("_s,
            (depth % 3) + 1, "px,1px,0);"_s));
        if (!(depth % 6)) {
            animatedIds.append(nested);
            probeIds.append(nested);
        }
    }
    probeIds.append(builder.leaf("position:relative;width:40px;height:20px;transform:translateZ(0);"_s));
    for (unsigned depth = 0; depth < deepChainDepth; ++depth)
        builder.close();
    builder.close();

    TestPageOptions options;
    options.configureSettings = [](Settings& settings) {
        settings.setAcceleratedCompositingEnabled(true);
    };
    BoxScene scene(builder.markup(), builder.count(), WTF::move(options));
    scene.frameView().enterCompositingMode();
    scene.frameView().updateLayoutAndStyleIfNeededRecursive();
    scene.frameView().flushCompositingStateIncludingSubframes();

    runShape("RenderGeometryMapWalk"_s, expectedChecksum, probeIds.size() * kBytesPerBoxQuery, 500, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        constexpr int scrollOffsets[] = { 120, 360, 640, 0 };
        for (int y : scrollOffsets) {
            scene.frameView().setScrollPosition(IntPoint(0, y));
            scene.frameView().flushCompositingStateIncludingSubframes();
            digest.mix(scene.renderView().usesCompositing());
            digest.mixIntRect(scene.renderView().documentRect());
            bytes += probeIds.size() * kBytesPerBoxQuery;
        }
        for (bool shifted : { true, false }) {
            for (unsigned i = 0; i < animatedIds.size(); ++i) {
                int dx = shifted ? 17 + static_cast<int>(i % 7) : static_cast<int>((i * 3) % 15);
                scene.styled(animatedIds[i]).setInlineStyleProperty(CSSPropertyID::Transform, makeString("translate3d("_s, dx, "px,0,0)"_s));
            }
            scene.frameView().updateLayoutAndStyleIfNeededRecursive();
            scene.frameView().flushCompositingStateIncludingSubframes();
            for (unsigned i = 0; i < probeIds.size(); i += 4) {
                if (auto* box = scene.boxOf(probeIds[i])) {
                    digest.mixIntRect(box->absoluteBoundingBoxRect(true));
                    digest.mixIntRect(box->pixelSnappedAbsoluteClippedOverflowRect());
                    bytes += kBytesPerBoxQuery * 2;
                }
            }
        }
        return PassResult { digest.value(), bytes };
    });
}

// Nested clipped, transformed, outlined, box-shadowed, positioned, and fixed boxes:
// exercises computeRectForRepaint and repaint-container propagation via
// RenderObject::pixelSnappedAbsoluteClippedOverflowRect and RenderObject::repaintRectangle.
TEST(RenderBoxGeometryBench, ComputeRectForRepaint)
{
    constexpr uint64_t expectedChecksum = 0xf6b2bc356da9527bULL;
    BoxMarkupBuilder builder(103);
    Vector<unsigned> targetIds;

    builder.open("position:relative;width:780px;height:580px;overflow:hidden;"_s);
    for (unsigned clipGroup = 0; clipGroup < 24; ++clipGroup) {
        unsigned outer = builder.open(makeString(
            "position:relative;overflow:"_s, (clipGroup % 2) ? "hidden"_s : "auto"_s,
            ";width:360px;height:120px;border:2px solid #222;border-radius:6px;padding:4px;margin:4px;transform:translateX("_s,
            (clipGroup % 5) * 2, "px);"_s));
        targetIds.append(outer);

        for (unsigned depth = 0; depth < 6; ++depth) {
            unsigned mid = builder.open(makeString(
                "position:relative;left:"_s, depth * 3, "px;top:2px;overflow:"_s,
                (depth == 2 || depth == 5) ? "hidden"_s : "visible"_s,
                ";outline:2px solid #080;box-shadow:3px 3px 6px rgba(0,0,0,0.3);"_s));
            targetIds.append(mid);
        }
        for (unsigned leafIndex = 0; leafIndex < 40; ++leafIndex) {
            int lx = builder.rng().between(-20, 380);
            int ly = builder.rng().between(-10, 140);
            targetIds.append(builder.leaf(makeString(
                "position:absolute;left:"_s, lx, "px;top:"_s, ly,
                "px;width:24px;height:18px;outline:1px solid #800;box-shadow:2px 4px 5px #000;"_s)));
        }
        for (unsigned depth = 0; depth < 6; ++depth)
            builder.close();
        builder.close();
    }
    targetIds.append(builder.leaf("position:fixed;left:10px;top:10px;width:100px;height:30px;outline:3px solid #008;"_s));
    builder.close();

    BoxScene scene(builder.markup(), builder.count());
    Vector<RenderBox*> boxes;
    boxes.reserveInitialCapacity(targetIds.size());
    for (unsigned id : targetIds) {
        if (auto* box = scene.boxOf(id))
            boxes.append(box);
    }

    runShape("ComputeRectForRepaint"_s, expectedChecksum, boxes.size() * kBytesPerBoxQuery, 2600, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        const LayoutRect dirtyRect(LayoutUnit(2), LayoutUnit(2), LayoutUnit(16), LayoutUnit(12));
        for (unsigned round = 0; round < 3; ++round) {
            for (auto* box : boxes) {
                digest.mixIntRect(box->pixelSnappedAbsoluteClippedOverflowRect());
                digest.mix(box->hasEmptyVisibleRectRespectingParentFrames());
                box->repaintRectangle(dirtyRect, true);
                bytes += kBytesPerBoxQuery * 2;
            }
        }
        digest.mixIntRect(scene.renderView().documentRect());
        return PassResult { digest.value(), bytes };
    });
}

// Deep and wide trees with overflowing children, negative margins, box-shadows, transforms, and
// mixed horizontal/vertical writing modes: exercises RenderBox layout and visual overflow-rect
// propagation on relayout.
TEST(RenderBoxGeometryBench, OverflowRectPropagation)
{
    constexpr uint64_t expectedChecksum = 0x9f358c8cc4671144ULL;
    BoxMarkupBuilder builder(104);
    Vector<unsigned> containerIds;
    Vector<unsigned> mutatedLeafIds;
    Vector<int> originalWidths;

    builder.open("position:relative;width:780px;"_s);
    for (unsigned branch = 0; branch < 30; ++branch) {
        ASCIILiteral writingMode = !(branch % 5) ? "writing-mode:vertical-rl;"_s : "writing-mode:horizontal-tb;"_s;
        ASCIILiteral overflowMode = !(branch % 3) ? "overflow:auto;"_s : ((branch % 3 == 1) ? "overflow:hidden;"_s : "overflow:visible;"_s);
        unsigned outer = builder.open(makeString(
            "position:relative;width:240px;height:60px;padding:4px;border:1px solid #333;margin:6px;"_s,
            writingMode, overflowMode));
        containerIds.append(outer);

        for (unsigned depth = 0; depth < 5; ++depth) {
            unsigned nested = builder.open("position:relative;width:180px;height:40px;overflow:visible;margin-left:-4px;"_s);
            containerIds.append(nested);
        }
        for (unsigned child = 0; child < 22; ++child) {
            int w = 40 + static_cast<int>((branch * 7 + child * 13) % 160);
            int marginLeft = static_cast<int>((child % 5) * 6) - 12;
            unsigned leaf = builder.leaf(makeString(
                "width:"_s, w, "px;height:14px;margin-left:"_s, marginLeft,
                "px;box-shadow:6px 4px 8px rgba(0,0,0,0.4);outline:2px solid #444;transform:translateX("_s,
                static_cast<int>(child % 4) * 3, "px);"_s));
            if (!(child % 4)) {
                mutatedLeafIds.append(leaf);
                originalWidths.append(w);
            }
        }
        for (unsigned depth = 0; depth < 5; ++depth)
            builder.close();
        builder.close();
    }
    builder.close();

    BoxScene scene(builder.markup(), builder.count());

    runShape("OverflowRectPropagation"_s, expectedChecksum, containerIds.size() * kBytesPerBoxQuery, 500, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        for (bool expanded : { true, false }) {
            for (unsigned i = 0; i < mutatedLeafIds.size(); ++i) {
                int w = expanded ? originalWidths[i] + 90 : originalWidths[i];
                int m = expanded ? -24 : (static_cast<int>(i % 5) * 6 - 12);
                auto& styled = scene.styled(mutatedLeafIds[i]);
                styled.setInlineStyleProperty(CSSPropertyID::Width, makeString(w, "px"_s));
                styled.setInlineStyleProperty(CSSPropertyID::MarginLeft, makeString(m, "px"_s));
            }
            scene.relayout();
            for (unsigned id : containerIds) {
                auto& element = scene.element(id);
                digest.mix(static_cast<uint32_t>(element.scrollWidth()));
                digest.mix(static_cast<uint32_t>(element.scrollHeight()));
                if (auto* box = scene.boxOf(id)) {
                    digest.mixIntRect(box->pixelSnappedAbsoluteClippedOverflowRect());
                    digest.mixLayoutRect(box->blockStartRelativePaddingBoxRect());
                }
                bytes += kBytesPerBoxQuery * 2;
            }
            digest.mixIntRect(scene.renderView().documentRect());
        }
        return PassResult { digest.value(), bytes };
    });
}

// Layered page with overlapping boxes, border-radius, clip-path, overflow clipping, transforms,
// pointer-events:none, and z-index contexts: exercises RenderBox::nodeAtPoint, hitTestVisualOverflow,
// hitTestBorderRadius, hitTestClipPath, and list-based hit-testing through Document::hitTest.
TEST(RenderBoxGeometryBench, BoxHitTest)
{
    constexpr uint64_t expectedChecksum = 0x54251640bf37a0afULL;
    BoxMarkupBuilder builder(105);

    builder.open("position:relative;width:780px;height:580px;overflow:hidden;"_s);
    for (unsigned i = 0; i < 900; ++i) {
        int left = builder.rng().between(0, 720);
        int top = builder.rng().between(0, 520);
        int width = builder.rng().between(24, 90);
        int height = builder.rng().between(18, 70);
        int z = builder.rng().between(-4, 12);
        StringBuilder style;
        style.append("position:absolute;left:"_s, left, "px;top:"_s, top, "px;width:"_s, width, "px;height:"_s, height, "px;z-index:"_s, z, ";"_s);
        switch (i % 6) {
        case 0:
            style.append("border-radius:14px;"_s);
            break;
        case 1:
            style.append("clip-path:circle(45% at 50% 50%);"_s);
            break;
        case 2:
            style.append("clip-path:polygon(10% 0%, 100% 20%, 85% 100%, 0% 80%);"_s);
            break;
        case 3:
            style.append("transform:rotate(12deg) scale(1.05);border-radius:8px;"_s);
            break;
        case 4:
            style.append("pointer-events:none;"_s);
            break;
        default:
            style.append("overflow:hidden;border:2px solid #000;"_s);
            break;
        }
        builder.leaf(style.toString());
    }
    builder.close();

    BoxScene scene(builder.markup(), builder.count());
    Vector<IntPoint> points;
    points.reserveInitialCapacity(600);
    BenchRng pointRng(205);
    for (int y = 10; y < 570; y += 28) {
        for (int x = 10; x < 770; x += 38)
            points.append(IntPoint(x, y));
    }
    while (points.size() < 600)
        points.append(IntPoint(pointRng.between(0, 779), pointRng.between(0, 579)));

    runShape("BoxHitTest"_s, expectedChecksum, points.size() * kBytesPerHitTest, 20, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        const HitTestRequest singleRequest(HitTestSource::User);
        const HitTestRequest listRequest(HitTestSource::User, {
            HitTestRequest::Type::ReadOnly,
            HitTestRequest::Type::Active,
            HitTestRequest::Type::DisallowUserAgentShadowContent,
            HitTestRequest::Type::CollectMultipleElements,
            HitTestRequest::Type::IncludeAllElementsUnderPoint,
        });

        for (unsigned i = 0; i < points.size(); ++i) {
            HitTestResult result(points[i]);
            bool hit = scene.document().hitTest(singleRequest, result);
            digest.mix(hit);
            digest.mix(scene.idOf(result.innerNonSharedElement()));
            digest.mixLayoutPoint(result.localPoint());
            bytes += kBytesPerHitTest;

            if (!(i % 10)) {
                HitTestResult listResult(points[i]);
                bool listHit = scene.document().hitTest(listRequest, listResult);
                digest.mix(listHit);
                const auto& nodes = listResult.listBasedTestResult();
                digest.mix(nodes.size());
                for (const auto& node : nodes) {
                    if (auto* element = dynamicDowncast<Element>(node))
                        digest.mix(scene.idOf(element));
                }
                bytes += kBytesPerHitTest * 2;
            }
        }
        return PassResult { digest.value(), bytes };
    });
}

// Rich DOM/render tree dumped through WebCore::externalRepresentation (RenderTreeAsText)
// across multiple deterministic RenderAsTextFlag combinations.
TEST(RenderBoxGeometryBench, RenderTreeAsTextDump)
{
    constexpr uint64_t expectedChecksum = 0x739bcb5c5ebafa84ULL;
    BoxMarkupBuilder builder(106);

    builder.open("position:relative;width:780px;padding:8px;border:2px solid #222;"_s);
    for (unsigned section = 0; section < 24; ++section) {
        builder.open(makeString(
            "position:relative;overflow:"_s, (section % 3) ? "visible"_s : "auto"_s,
            ";border:1px solid #444;padding:6px;margin:4px;border-radius:4px;"_s));
        builder.leaf("font:14px/1.3 sans-serif;margin-bottom:4px;"_s, "RenderTreeAsText geometry section heading"_s);
        builder.open("position:relative;transform:translateX(4px);padding:2px;"_s);
        for (unsigned item = 0; item < 12; ++item) {
            int z = static_cast<int>(item % 5) - 1;
            ASCIILiteral extra = !(item % 6) ? "-webkit-box-reflect:below 2px;"_s : (!(item % 4) ? "position:sticky;top:4px;"_s : ""_s);
            builder.leaf(makeString(
                "position:relative;z-index:"_s, z, ";width:"_s, 80 + (item * 19) % 140,
                "px;height:18px;margin:2px;padding:2px;border:1px solid #888;box-shadow:2px 2px 3px #000;"_s, extra),
                !(item % 3) ? "box text"_s : ""_s);
        }
        builder.close();
        builder.close();
    }
    builder.close();

    BoxScene scene(builder.markup(), builder.count());

    runShape("RenderTreeAsTextDump"_s, expectedChecksum, 10000, 450, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        const OptionSet<RenderAsTextFlag> flagSets[] = {
            { },
            { RenderAsTextFlag::ShowAllLayers, RenderAsTextFlag::ShowLayerNesting, RenderAsTextFlag::ShowOverflow, RenderAsTextFlag::ShowIDAndClass },
            { RenderAsTextFlag::ShowCompositedLayers, RenderAsTextFlag::ShowLayerFragments },
        };
        for (auto flags : flagSets) {
            String dump = externalRepresentation(&scene.frame(), flags);
            digest.mixString(dump);
            bytes += static_cast<uint64_t>(dump.length()) * 2;
        }
        return PassResult { digest.value(), bytes };
    });
}

// Scrollable containers with nested position:sticky headers/footers/sidebars plus relative, absolute,
// and fixed boxes: exercises RenderBoxModelObject sticky-offset and containing-block geometry across
// scroll position updates.
TEST(RenderBoxGeometryBench, StickyPositionedGeometry)
{
    constexpr uint64_t expectedChecksum = 0x78bc73d2d41d0ddaULL;
    BoxMarkupBuilder builder(107);
    Vector<unsigned> scrollerIds;
    Vector<unsigned> stickyIds;
    Vector<unsigned> positionedIds;

    builder.open("position:relative;width:780px;height:1400px;"_s);
    positionedIds.append(builder.leaf("position:fixed;right:12px;top:12px;width:90px;height:28px;"_s));

    for (unsigned s = 0; s < 10; ++s) {
        unsigned scroller = builder.open("position:relative;overflow:auto;width:720px;height:120px;border:2px solid #333;padding:4px;margin:8px;"_s);
        scrollerIds.append(scroller);

        builder.open("position:relative;width:1200px;height:680px;"_s);
        stickyIds.append(builder.leaf("position:sticky;top:6px;left:8px;width:240px;height:22px;z-index:3;"_s));

        for (unsigned group = 0; group < 4; ++group) {
            builder.open("position:relative;width:1100px;height:140px;margin:8px 0;border:1px solid #666;"_s);
            stickyIds.append(builder.leaf(makeString("position:sticky;top:"_s, 10 + group * 4, "px;width:180px;height:20px;z-index:2;"_s)));
            stickyIds.append(builder.leaf("position:sticky;left:16px;bottom:8px;width:120px;height:18px;"_s));
            for (unsigned item = 0; item < 8; ++item) {
                unsigned id = builder.leaf(makeString(
                    "position:"_s, (item % 2) ? "relative"_s : "absolute"_s,
                    ";left:"_s, 40 + item * 110, "px;top:"_s, 28 + (item % 3) * 24,
                    "px;width:84px;height:18px;border:1px solid #999;padding:2px;"_s));
                positionedIds.append(id);
            }
            builder.close();
        }
        builder.close();
        builder.close();
    }
    builder.close();

    BoxScene scene(builder.markup(), builder.count());

    runShape("StickyPositionedGeometry"_s, expectedChecksum, (stickyIds.size() + positionedIds.size()) * kBytesPerBoxQuery, 320, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        constexpr int scrollY[] = { 0, 120, 260, 420, 0 };
        constexpr int scrollX[] = { 0, 80, 220, 340, 0 };
        for (unsigned step = 0; step < 5; ++step) {
            for (unsigned scrollerId : scrollerIds) {
                auto& scroller = scene.element(scrollerId);
                scroller.setScrollTop(scrollY[step]);
                scroller.setScrollLeft(scrollX[step]);
            }
            scene.frameView().setScrollPosition(IntPoint(0, step == 2 ? 180 : 0));
            scene.relayout();

            for (unsigned id : stickyIds) {
                auto& element = scene.element(id);
                digest.mixFloatRect(element.boundingClientRect());
                digest.mix(static_cast<uint32_t>(element.offsetLeft()));
                digest.mix(static_cast<uint32_t>(element.offsetTop()));
                if (auto* box = scene.boxOf(id)) {
                    digest.mixFloatPoint(box->localToAbsolute(FloatPoint(), MapCoordinatesMode::UseTransforms));
                    digest.mixFloatPoint(box->localToAbsolute(FloatPoint(), MapCoordinatesMode::IgnoreStickyOffsets));
                }
                bytes += kBytesPerBoxQuery * 3;
            }
            for (unsigned i = 0; i < positionedIds.size(); i += 4) {
                auto& element = scene.element(positionedIds[i]);
                digest.mixFloatRect(element.boundingClientRect());
                digest.mix(static_cast<uint32_t>(element.clientWidth()));
                digest.mix(static_cast<uint32_t>(element.clientHeight()));
                bytes += kBytesPerBoxQuery;
            }
        }
        return PassResult { digest.value(), bytes };
    });
}

// Nested transformed, scrolled, bordered, padded, rounded, RTL, and vertical-writing-mode boxes:
// exercises RenderBoxModelObject border/padding geometry, RenderBox borderRadii/scrollable queries,
// absoluteContentQuad, localToAbsolute with transforms, and Element offset/client/boundingClientRect.
TEST(RenderBoxGeometryBench, TransformedScrolledGeometry)
{
    constexpr uint64_t expectedChecksum = 0xed7a82e4eb0f7ae4ULL;
    BoxMarkupBuilder builder(108);
    Vector<unsigned> scrollerIds;
    Vector<unsigned> boxIds;

    builder.open("position:relative;width:780px;height:580px;"_s);
    for (unsigned tree = 0; tree < 16; ++tree) {
        ASCIILiteral dirAndMode = !(tree % 4)
            ? "direction:rtl;writing-mode:horizontal-tb;"_s
            : ((tree % 4 == 1) ? "writing-mode:vertical-rl;"_s : "direction:ltr;writing-mode:horizontal-tb;"_s);
        unsigned scroller = builder.open(makeString(
            "position:relative;overflow:auto;width:340px;height:110px;border:3px solid #222;border-radius:10px 6px 12px 4px;padding:6px 8px;margin:4px;box-sizing:"_s,
            (tree % 2) ? "border-box;"_s : "content-box;"_s, dirAndMode));
        scrollerIds.append(scroller);
        boxIds.append(scroller);

        for (unsigned depth = 0; depth < 6; ++depth) {
            unsigned nested = builder.open(makeString(
                "position:relative;width:280px;height:80px;border:"_s, 1 + (depth % 3), "px solid #555;padding:"_s,
                2 + depth, "px;border-radius:"_s, 4 + 2 * depth, "px;transform-origin:25% 35%;transform:translate3d("_s,
                3 * depth, "px,"_s, 2 * depth, "px,0) rotate("_s, static_cast<int>(depth % 5) - 2,
                "deg) scale(0.97);"_s));
            boxIds.append(nested);
        }
        for (unsigned leaf = 0; leaf < 42; ++leaf) {
            unsigned id = builder.leaf(makeString(
                "display:inline-block;width:"_s, 24 + (leaf % 5) * 10, "px;height:"_s, 16 + (leaf % 4) * 6,
                "px;margin:2px;padding:"_s, 1 + (leaf % 4), "px;border:"_s, 1 + (leaf % 3),
                "px solid #777;border-radius:"_s, (leaf % 6) * 2, "px;box-sizing:"_s,
                (leaf % 2) ? "border-box;"_s : "content-box;"_s,
                "transform:skewX("_s, static_cast<int>(leaf % 3) - 1, "deg);"_s));
            boxIds.append(id);
        }
        for (unsigned depth = 0; depth < 6; ++depth)
            builder.close();
        builder.close();
    }
    builder.close();

    BoxScene scene(builder.markup(), builder.count());
    for (unsigned i = 0; i < scrollerIds.size(); ++i) {
        scene.element(scrollerIds[i]).setScrollTop(15 + static_cast<int>(i % 5) * 12);
        scene.element(scrollerIds[i]).setScrollLeft(10 + static_cast<int>(i % 4) * 8);
    }
    scene.relayout();

    runShape("TransformedScrolledGeometry"_s, expectedChecksum, boxIds.size() * kBytesPerBoxQuery, 550, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        const FloatPoint samplePoint(5.0f, 5.0f);
        for (unsigned id : boxIds) {
            auto& element = scene.element(id);
            digest.mixFloatRect(element.boundingClientRect());
            digest.mix(static_cast<uint32_t>(element.offsetLeft()));
            digest.mix(static_cast<uint32_t>(element.offsetTop()));
            digest.mix(static_cast<uint32_t>(element.offsetWidth()));
            digest.mix(static_cast<uint32_t>(element.offsetHeight()));
            if (auto* box = scene.boxOf(id)) {
                digest.mixLayoutUnit(WebCore::borderLeft(*box));
                digest.mixLayoutUnit(WebCore::borderTop(*box));
                digest.mixLayoutUnit(WebCore::paddingLeft(*box));
                digest.mixLayoutUnit(WebCore::paddingTop(*box));
                digest.mixRadii(box->borderRadii());
                digest.mix(box->canBeScrolledAndHasScrollableArea());
                digest.mixFloatQuad(box->absoluteContentQuad());
                digest.mixFloatPoint(box->localToAbsolute(samplePoint, MapCoordinatesMode::UseTransforms));
            }
            bytes += kBytesPerBoxQuery * 3;
        }
        return PassResult { digest.value(), bytes };
    });
}

// Realistic mixed web-page scene: sticky header, scrolled sidebar, text paragraphs, transformed
// cards with border-radius and box-shadow, reflection (-webkit-box-reflect), marquee, dynamic
// DOM/style/scroll mutations, coordinate mapping, repaint rects, hit-testing, and RenderTreeAsText.
TEST(RenderBoxGeometryBench, MixedRealisticPage)
{
    constexpr uint64_t expectedChecksum = 0x0f8f781593b51679ULL;
    BoxMarkupBuilder builder(109);
    Vector<unsigned> cardIds;

    builder.open("position:relative;width:780px;font:14px/1.4 sans-serif;"_s);
    unsigned headerId = builder.leaf("position:sticky;top:0;height:40px;padding:8px;border-bottom:2px solid #222;z-index:10;"_s, "Site Header Navigation"_s);
    unsigned marqueeId = builder.openTag("marquee"_s, ""_s, "width:760px;height:22px;overflow:hidden;"_s);
    builder.text("Live ticker item for RenderMarquee coverage"_s);
    builder.closeTag("marquee"_s);

    builder.open("display:flex;width:780px;"_s);
    unsigned sidebarId = builder.open("overflow:auto;width:180px;height:480px;padding:6px;border-right:1px solid #ccc;flex-shrink:0;"_s);
    for (unsigned item = 0; item < 36; ++item)
        builder.leaf("padding:4px 6px;margin:2px 0;border:1px solid #ddd;border-radius:4px;"_s, "Sidebar navigation link"_s);
    builder.close();

    unsigned mainId = builder.open("position:relative;flex:1;padding:10px;"_s);
    for (unsigned card = 0; card < 32; ++card) {
        unsigned cardId = builder.open(makeString(
            "position:relative;display:inline-block;width:165px;height:92px;margin:6px;padding:8px;border:1px solid #999;border-radius:8px;box-shadow:2px 3px 6px rgba(0,0,0,0.2);transform:translateY("_s,
            static_cast<int>(card % 3) * 2, "px);"_s,
            !(card % 8) ? "-webkit-box-reflect:below 2px;"_s : ""_s));
        cardIds.append(cardId);
        builder.leaf("font-weight:bold;margin-bottom:4px;"_s, "Card title text"_s);
        builder.leaf("overflow:hidden;height:40px;"_s, "Realistic paragraph content inside a transformed and shadowed card box."_s);
        builder.leaf("position:absolute;right:6px;top:6px;width:18px;height:18px;border-radius:9px;"_s);
        builder.close();
    }
    builder.close();
    builder.close();
    builder.close();

    BoxScene scene(builder.markup(), builder.count());

    runShape("MixedRealisticPage"_s, expectedChecksum, 20000, 320, [&] {
        BenchDigest digest;
        uint64_t bytes = 0;
        Vector<Ref<Element>> added;

        // Mutate sidebar scroll, card transforms/sizes, toggle one card's display, and append dynamic badges.
        scene.element(sidebarId).setScrollTop(140);
        scene.frameView().setScrollPosition(IntPoint(0, 90));
        for (unsigned i = 0; i < cardIds.size(); i += 4) {
            auto& card = scene.styled(cardIds[i]);
            card.setInlineStyleProperty(CSSPropertyID::Transform, "translateY(6px) scale(1.03)"_s);
            card.setInlineStyleProperty(CSSPropertyID::Width, "178px"_s);
            Ref badge = HTMLDivElement::create(scene.document());
            badge->setInlineStyleProperty(CSSPropertyID::Position, CSSValueID::Absolute);
            badge->setInlineStyleProperty(CSSPropertyID::Left, "4px"_s);
            badge->setInlineStyleProperty(CSSPropertyID::Top, "4px"_s);
            badge->setInlineStyleProperty(CSSPropertyID::Width, "12px"_s);
            badge->setInlineStyleProperty(CSSPropertyID::Height, "12px"_s);
            if (!card.appendChild(badge).hasException())
                added.append(WTF::move(badge));
        }
        scene.styled(cardIds.last()).setInlineStyleProperty(CSSPropertyID::Display, CSSValueID::None);
        scene.relayout();

        // Geometry + repaint queries on mutated state.
        digest.mixFloatRect(scene.element(headerId).boundingClientRect());
        digest.mixFloatRect(scene.element(marqueeId).boundingClientRect());
        digest.mixFloatRect(scene.element(mainId).boundingClientRect());
        for (unsigned cardId : cardIds) {
            if (auto* box = scene.boxOf(cardId)) {
                digest.mixFloatPoint(box->localToAbsolute(FloatPoint(4.0f, 4.0f), MapCoordinatesMode::UseTransforms));
                digest.mixIntRect(box->pixelSnappedAbsoluteClippedOverflowRect());
                bytes += kBytesPerBoxQuery * 2;
            }
        }

        // Hit-test across the page.
        const HitTestRequest request(HitTestSource::User);
        for (int y = 20; y <= 540; y += 65) {
            for (int x = 30; x <= 730; x += 100) {
                HitTestResult result(IntPoint(x, y));
                bool hit = scene.document().hitTest(request, result);
                digest.mix(hit);
                digest.mix(scene.idOf(result.innerNonSharedElement()));
                bytes += kBytesPerHitTest;
            }
        }

        // RenderTreeAsText dump of the mutated page.
        String dump = externalRepresentation(&scene.frame(), { RenderAsTextFlag::ShowOverflow, RenderAsTextFlag::ShowIDAndClass });
        digest.mixString(dump);
        bytes += static_cast<uint64_t>(dump.length()) * 2;

        // Restore tree to its original state so repeated passes execute identical work.
        while (!added.isEmpty())
            static_cast<void>(added.takeLast()->remove());
        scene.styled(cardIds.last()).setInlineStyleProperty(CSSPropertyID::Display, CSSValueID::InlineBlock);
        for (unsigned i = 0; i < cardIds.size(); i += 4) {
            auto& card = scene.styled(cardIds[i]);
            card.setInlineStyleProperty(CSSPropertyID::Transform, makeString("translateY("_s, static_cast<int>(i % 3) * 2, "px)"_s));
            card.setInlineStyleProperty(CSSPropertyID::Width, "165px"_s);
        }
        scene.element(sidebarId).setScrollTop(0);
        scene.frameView().setScrollPosition(IntPoint(0, 0));
        scene.relayout();

        return PassResult { digest.value(), bytes };
    });
}

} // namespace TestWebKitAPI
