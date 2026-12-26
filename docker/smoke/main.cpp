#include <array>
#include <stdexcept>

import stucanvas;

int main() {
    using namespace stucanvas::modeling;

    // 1. Typst -> SvgX2d FBIP smoke check
    const auto doc = stucanvas::svgx::createSVGXFromTypstString({
        .typstUtf8 = "#block[SDK] <sdk-label>",
        .targetCanvasRect = {.maxX = 160, .maxY = 90},
    });
    const SvgX2d placed = SvgX2d(doc).translate({2.0, 0.0});
    if (!placed.document().containsId("sdk-label")) {
        throw std::runtime_error("Missing Typst label");
    }

    // 2. CGAL 6.2.1 Mesh3d FBIP smoke check
    const Mesh3d obb = Mesh3d::box({2.0, 1.0, 0.5}, true)
        .rotate({15.0, 25.0, 0.0})
        .optimalBoundingBox();
    if (obb.empty() || !obb.isManifold()) {
        throw std::runtime_error("Unexpected OBB mesh state");
    }

    // 3. SoundHub offline PCM smoke check
    stucanvas::sound::SoundHub sound({.enableSdlPlayback = false});
    const std::array samples{0.2f, 0.2f};
    auto clip = sound.cmdCreateSoundFromPcm({.interleavedSamples = samples, .channels = 1});
    sound.playSound(clip, {.atTimeSec = 0});
    if (sound.renderStep(0.01).size() != 960) {
        throw std::runtime_error("Unexpected PCM size");
    }

    // 4. Storm physics & Shadow UI smoke check
    stucanvas::storm::PhysicsWorld3D physics;
    (void)physics;
    const auto uiDoc = stucanvas::shadow::Column(
        stucanvas::shadow::Text("SDK OK")
    ).compile({.widthPx = 320.0, .heightPx = 120.0});
    if (uiDoc.width <= 0.0 || uiDoc.height <= 0.0) {
        throw std::runtime_error("Unexpected Shadow UI compile result");
    }
}
