#pragma once

// Include after the module declaration in geometry implementation units only.
namespace stucanvas::geometry::detail {

[[nodiscard]] SCanvasAsset buildVectorPaths(const VectorPath3dDesc& desc);
// Solid fills and strokes only. Group opacity is applied to individual draws;
// isolated group compositing and Skia-specific render effects are not reproduced.
[[nodiscard]] SCanvasAsset buildVectorPathsFromSvgX(
    const svgx::SvgXDocument& doc, const SvgXToSCanvasDesc& desc);

[[nodiscard]] SCanvasAsset applySCanvasWriteAnimation(
    const SCanvasAsset& source, double progress, const SvgXWriteAnimationConfig& config);

} // namespace stucanvas::geometry::detail
