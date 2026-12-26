#pragma once

// Include after the module declaration in geometry implementation units only.
namespace stucanvas::modeling::detail {

[[nodiscard]] VectorAsset buildVectorPaths(const VectorPath3dDesc& desc);
// Solid fills and strokes only. Group opacity is applied to individual draws;
// isolated group compositing and Skia-specific render effects are not reproduced.
[[nodiscard]] VectorAsset buildVectorPathsFromSvgX(
    const svgx::SvgXDocument& doc, const SvgXToVectorDesc& desc);

[[nodiscard]] VectorAsset applyVectorWriteAnimation(
    const VectorAsset& source, double progress, const SvgXWriteAnimationConfig& config);

} // namespace stucanvas::modeling::detail
