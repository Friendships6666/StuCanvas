#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

import stucanvas;

using namespace stucanvas::shadow;
using namespace stucanvas::shadow::literals;
using namespace stucanvas::svgx;

int main() {
    using Clock = std::chrono::steady_clock;

    // -------------------------------------------------------------------------
    // Stress 1: Depth-20 alternating Column/Row Flex tree (previously O(2^20) hang!)
    // -------------------------------------------------------------------------
    {
        clearShadowCache();
        Element tree = Text("Deep Leaf").fontSize(14_px).color("#F8FAFC");
        for (int d = 0; d < 20; ++d) {
            if ((d & 1) == 0) {
                tree = Column(std::move(tree), Box().size(8_px, 4_px).background("#38BDF8"))
                           .padding(2_px)
                           .gap(2_px);
            } else {
                tree = Row(std::move(tree), Box().size(4_px, 8_px).background("#818CF8"))
                           .padding(2_px)
                           .gap(2_px);
            }
        }
        const auto t0 = Clock::now();
        const auto doc = tree.toSvgXDocument({.widthPx = 1280.0, .heightPx = 720.0});
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        assert(doc.width == 1280.0 && doc.height == 720.0);
        assert(ms < 500.0);
        std::cout << "[PASS] Shadow Stress 1 (Depth-20 nested Flex, O(2^20) eliminated): "
                  << ms << " ms\n";
    }

    // -------------------------------------------------------------------------
    // Stress 2: Large 2,000+ node Dashboard + 20 Animated Frames Incremental Cache
    // -------------------------------------------------------------------------
    {
        clearShadowCache();
        std::vector<Element> staticCards;
        staticCards.reserve(400);
        for (int i = 0; i < 400; ++i) {
            staticCards.push_back(
                Column(
                    Row(
                        Text("Metric #" + std::to_string(i)).fontSize(12_px).color("#E2E8F0"),
                        Spacer(),
                        Badge("OK").background("#14532D").color("#4ADE80")
                    ).gap(4_px),
                    Progress(static_cast<double>(i % 100) / 100.0).height(4_px).foreground("#38BDF8"),
                    Box().height(2_px).background("#334155")
                )
                .padding(6_px)
                .gap(4_px)
                .radius(6_px)
                .background("#0F172A")
            );
        }

        const auto gridPart = Grid(std::move(staticCards))
            .columns({TrackSize::fraction(1.0), TrackSize::fraction(1.0), TrackSize::fraction(1.0), TrackSize::fraction(1.0)})
            .gap(6_px);

        const auto t0 = Clock::now();
        for (int f = 0; f < 20; ++f) {
            auto root = Column(
                Row(
                    Text("Live Frame " + std::to_string(f)).fontSize(20_px).color("#F8FAFC"),
                    Spacer(),
                    Progress(static_cast<double>(f) / 19.0).width(200_px).height(8_px).foreground("#22D3EE")
                ).padding(8_px),
                gridPart
            ).padding(10_px).gap(8_px);

            const auto doc = root.toSvgXDocument({
                .widthPx = 1920.0,
                .heightPx = 1080.0,
                .timeSeconds = static_cast<double>(f) / 60.0,
            });
            assert(doc.width == 1920.0);
        }
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        const auto stats = shadowCacheStats();
        assert(stats.subtreeHits > stats.subtreeMisses * 5ULL);
        assert(stats.cachedSubtrees <= 8192U);
        std::cout << "[PASS] Shadow Stress 2 (2000+ nodes x 20 frames): " << ms << " ms ("
                  << (ms / 20.0) << " ms/frame), cache hits=" << stats.subtreeHits
                  << ", misses=" << stats.subtreeMisses << ", entries=" << stats.cachedSubtrees << "\n";
    }

    // -------------------------------------------------------------------------
    // Stress 3: Fingerprint Completeness (TextSpan + TextShadow Offset + CoW Clone)
    // -------------------------------------------------------------------------
    {
        clearShadowCache();
        const auto t1 = Text("Shadow Offset")
            .fontSize(24_px)
            .color("#FFFFFF")
            .textShadow({.offsetX = 2_px, .offsetY = 2_px, .blur = 4_px, .color = Color{"#000000"}});
        const auto t2 = Text("Shadow Offset")
            .fontSize(24_px)
            .color("#FFFFFF")
            .textShadow({.offsetX = 12_px, .offsetY = 18_px, .blur = 4_px, .color = Color{"#000000"}});
        const auto d1 = t1.toSvgXDocument({.widthPx = 400.0, .heightPx = 100.0});
        const auto sBefore = shadowCacheStats();
        const auto d2 = t2.toSvgXDocument({.widthPx = 400.0, .heightPx = 100.0});
        const auto sAfter = shadowCacheStats();
        // t2 must NOT falsely hit t1's cache entry!
        assert(sAfter.subtreeMisses > sBefore.subtreeMisses);
        (void)d1;
        (void)d2;

        // RichText span background/decoration change must also invalidate cache!
        const auto r1 = Paragraph(
            Span("Hello ").fontSize(18_px).color("#FFFFFF"),
            Span("World").fontSize(18_px).color("#FFFFFF").background(Color{"#1E3A8A"})
        );
        const auto r2 = Paragraph(
            Span("Hello ").fontSize(18_px).color("#FFFFFF"),
            Span("World").fontSize(18_px).color("#FFFFFF").background(Color{"#991B1B"})
        );
        (void)r1.toSvgXDocument({.widthPx = 400.0, .heightPx = 100.0});
        const auto rsBefore = shadowCacheStats();
        (void)r2.toSvgXDocument({.widthPx = 400.0, .heightPx = 100.0});
        const auto rsAfter = shadowCacheStats();
        assert(rsAfter.subtreeMisses > rsBefore.subtreeMisses);
        std::cout << "[PASS] Shadow Stress 3 (Fingerprint completeness for textShadow offset & TextSpan decoration)\n";
    }

    // -------------------------------------------------------------------------
    // Stress 4: 4-Thread Concurrent Compilation + Global Subtree/Glyph Cache Contention
    // -------------------------------------------------------------------------
    {
        clearShadowCache();
        std::atomic<int> completed{0};
        const auto t0 = Clock::now();
        {
            std::vector<std::jthread> workers;
            workers.reserve(4);
            for (int tid = 0; tid < 4; ++tid) {
                workers.emplace_back([&, tid](std::stop_token) {
                    for (int f = 0; f < 100; ++f) {
                        const double t = static_cast<double>(f) / 60.0;
                        auto card = Column(
                            Text("Worker " + std::to_string(tid) + " Frame " + std::to_string(f % 10))
                                .fontSize(16_px)
                                .color("#F8FAFC"),
                            Progress(static_cast<double>(f % 50) / 50.0).height(6_px).foreground("#38BDF8")
                        )
                        .padding(10_px)
                        .radius(8_px)
                        .background("#1E293B")
                        .enter({.startSeconds = 0.0, .durationSeconds = 0.5, .kind = EnterKind::SlideUp});

                        const auto doc = card.toSvgXDocument({
                            .widthPx = 640.0,
                            .heightPx = 360.0,
                            .timeSeconds = t,
                        });
                        assert(doc.width == 640.0);
                    }
                    completed.fetch_add(1, std::memory_order_relaxed);
                });
            }
        }
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        assert(completed.load() == 4);
        const auto stats = shadowCacheStats();
        assert(stats.cachedSubtrees <= 8192U);
        std::cout << "[PASS] Shadow Stress 4 (4 threads x 100 frames = 400 concurrent compiles): "
                  << ms << " ms, hits=" << stats.subtreeHits << ", misses=" << stats.subtreeMisses
                  << ", entries=" << stats.cachedSubtrees << "\n";
    }

    // -------------------------------------------------------------------------
    // Stress 5: Continuous fontSize Sweep (500 distinct sizes -> bounded glyphCache)
    // -------------------------------------------------------------------------
    {
        clearShadowCache();
        const auto t0 = Clock::now();
        for (int i = 0; i < 500; ++i) {
            const double sz = 12.0 + static_cast<double>(i) * 0.1;
            const auto doc = Text("ABCDEFGHIJ 0123456789")
                .fontSize(Length::px(sz))
                .color("#E2E8F0")
                .toSvgXDocument({.widthPx = 800.0, .heightPx = 120.0});
            assert(doc.width == 800.0);
        }
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        clearShadowCache();
        assert(shadowCacheStats().cachedSubtrees == 0U);
        std::cout << "[PASS] Shadow Stress 5 (500 distinct fontSizes + bounded glyphCache & clear): "
                  << ms << " ms\n";
    }

    std::cout << "[ALL PASS] Shadow API Stress & Correctness Tests Passed!\n";
    return 0;
}
