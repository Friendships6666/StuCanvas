#include <array>
#include <stdexcept>

import stucanvas;

int main() {
    stucanvas::geometry::GeoArtDag dag;
    const auto doc = stucanvas::svgx::createSVGXFromTypstString({
        .typstUtf8 = "#block[SDK] <sdk-label>",
        .targetCanvasRect = {.maxX = 160, .maxY = 90},
    });
    const auto node = dag.createSvgX(doc);
    const auto placed = dag.createSvgXTransform({.svgxNodeId = node, .transform = {.tx = 2}});
    if (!dag.svgx(placed).containsId("sdk-label")) throw std::runtime_error("Missing Typst label");
    stucanvas::sound::SoundHub sound({.enableSdlPlayback = false});
    const std::array samples{0.2f, 0.2f};
    auto clip = sound.cmdCreateSoundFromPcm({.interleavedSamples = samples, .channels = 1});
    sound.playSound(clip, {.atTimeSec = 0});
    if (sound.renderStep(0.01).size() != 960) throw std::runtime_error("Unexpected PCM size");
    stucanvas::physics::PhysicsWorld3D physics;
}
