#include <type_traits>

import stucanvas;

namespace {

using namespace stucanvas::art;
using namespace stucanvas::sound;

// The empty first clause tests the would-be sentinel bypass as well as
// ordinary positional initialization. Default construction must still work.
template <class T>
concept NamedOnly = std::is_aggregate_v<T> && requires { T{}; } &&
    (!requires { T{{}}; }) && (!requires { T{1, 2, 3, 4}; });

template <class... Ts>
constexpr bool namedOnly = (NamedOnly<Ts> && ...);

static_assert(namedOnly<
    PointStyle, CurveStyle, PlaneStyle, TextureAsset, OpenPbrMaterialNode,
    AnimeMaterialNode, VolumeMaterialNode,
    OpenPbrPrincipledDesc, GlassMaterialDesc, IridescentMaterialDesc, SubsurfaceWaxDesc,
    SmokeVolumeDesc, FireVolumeDesc,
    SoundFromMemoryDesc, SoundFromPcmDesc, SoundPlayOptions, SoundHubConfig,
    stucanvas::modeling::SvgXWarpConfig,
    stucanvas::graphics::DrawRequest,
    stucanvas::graphics::Camera3DConfig, stucanvas::graphics::SceneLight3D,
    stucanvas::graphics::SceneEnvironment3D, stucanvas::graphics::SceneIntegrator3D,
    stucanvas::graphics::SceneDenoiser3D, stucanvas::graphics::SceneDlss3D,
    stucanvas::graphics::SceneAiGen3D, stucanvas::graphics::SceneSettings3D,
    stucanvas::graphics::ArtScene3DConfig,
    stucanvas::physics::RigidBody3DDesc, stucanvas::timeline::Clip,
    stucanvas::svgx::SvgXFromTypstDesc, stucanvas::svgx::SvgXFromTypstStringDesc,
    stucanvas::svgx::SvgXFromTypstFileDesc>);

static_assert(requires (ArtStore& store, SoundHub& sound, SoundHandle handle) {
    store.addOpenPbrMaterial(makeIridescentMaterial({
        .baseColor = {0.12f, 0.18f, 0.32f, 1.0f},
        .thinFilmThicknessNm = 460.0f, .thinFilmIor = 1.42f,
    }));
    store.addTextureRgba8({.width = 1, .height = 1, .rgba = {1, 2, 3, 4}});
    sound.cmdCreateSoundFromMemory({.encodedBytes = {}, .formatHint = "wav"});
    sound.cmdCreateSoundFromPcm({.sampleRate = 48000, .channels = 2});
    sound.playSound(handle, {.gain = 0.5f, .atTimeSec = 0.02});
});

template <class F> concept LegacyIridescent = requires (F f) {
    f({0.12f, 0.18f, 0.32f, 1.0f}, 460.0f, 1.42f);
};
template <class Store> concept LegacyTexture = requires (Store& store) {
    store.addTextureRgba8(1, 1, {1, 2, 3, 4});
};
template <class Hub> concept LegacyPcm = requires (Hub& sound) {
    sound.cmdCreateSoundFromPcm({}, 48000, 2);
};
template <class Hub> concept LegacyMemory = requires (Hub& sound) {
    sound.cmdCreateSoundFromMemory({}, "wav");
};
template <class Hub> concept LegacyPlay = requires (Hub& sound, SoundHandle handle) {
    sound.playSound(handle, 0.5f, 0.02, 1.0, 0.0f);
};
template <class T> concept SoundInitByCopyingGuard = requires (T value) {
    T{value.designatedInitOnly};
};

static_assert(requires (stucanvas::svgx::SvgXRect rect) {
    stucanvas::svgx::createSVGXFromTypst({.typstSourceOrPath = "= Preview", .targetCanvasRect = rect});
    stucanvas::svgx::createSVGXFromTypstString({.typstUtf8 = "= Preview", .targetCanvasRect = rect});
    stucanvas::svgx::createSVGXFromTypstFile({.filePath = "preview.typ", .targetCanvasRect = rect});
});
template <class F> concept LegacyTypst = requires (F f, stucanvas::svgx::SvgXRect rect) {
    f("preview.typ", rect);
};
static_assert(!LegacyTypst<decltype(&stucanvas::svgx::createSVGXFromTypst)>);
static_assert(!LegacyTypst<decltype(&stucanvas::svgx::createSVGXFromTypstString)>);
static_assert(!LegacyTypst<decltype(&stucanvas::svgx::createSVGXFromTypstFile)>);

static_assert(!LegacyIridescent<decltype(&makeIridescentMaterial)>);
static_assert(!LegacyTexture<ArtStore> && !LegacyPcm<SoundHub> && !LegacyPlay<SoundHub>);
static_assert(!LegacyMemory<SoundHub> && !SoundInitByCopyingGuard<SoundPlayOptions>);

} // namespace

int main() {
    using namespace stucanvas::graphics;
    SceneSettings3D studio{};
    applyThreePointStudioLighting(studio);
    if (studio.lights.size() != 3U) return 1;
    if (studio.environment.kind != EnvironmentKind::Procedural) return 2;
    if (studio.lights[0].kind != LightKind::Directional) return 3;
    if (studio.lights[1].kind != LightKind::Point) return 4;
    if (studio.lights[2].kind != LightKind::Spot) return 5;

    SceneSettings3D outdoor{};
    applyOutdoorSunLighting(outdoor);
    if (outdoor.lights.size() != 1U) return 6;
    if (outdoor.environment.kind != EnvironmentKind::PhysicalSky) return 7;
    if (outdoor.lights[0].kind != LightKind::Directional) return 8;
    return 0;
}
