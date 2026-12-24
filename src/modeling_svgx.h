#pragma once

// Include after the module declaration in geometry implementation units only.
namespace stucanvas::modeling::detail {

[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXTransform(
    const stucanvas::svgx::SvgXDocument& source, const stucanvas::svgx::SvgXTransform& transform,
    std::string_view targetId, bool replaceExisting);
void validateSvgXContours(const SvgXFlattenedContours& contours);

[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXWriteAnimation(const stucanvas::svgx::SvgXDocument& sourceDoc,
                                                   double progress,
                                                   const SvgXWriteAnimationConfig& config);
[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXWarp(const stucanvas::svgx::SvgXDocument& sourceDoc,
                                         const SvgXWarpConfig& config);
[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXLocalWarp(const stucanvas::svgx::SvgXDocument& sourceDoc,
                                              const SvgXLocalWarpConfig& config);
[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXBoolean(const stucanvas::svgx::SvgXDocument& docA,
                                            const stucanvas::svgx::SvgXDocument& docB,
                                            SvgXBooleanOp op);
[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXCut(const stucanvas::svgx::SvgXDocument& sourceDoc,
                                        const SvgXCutConfig& config);
[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXCutByDocument(const stucanvas::svgx::SvgXDocument& sourceDoc,
                                                  const stucanvas::svgx::SvgXDocument& cutterDoc,
                                                  SvgXCutSide side);
[[nodiscard]] SvgXFlattenedContours extractSvgXContours(const stucanvas::svgx::SvgXDocument& doc,
                                                        std::uint32_t curveSubdivisions,
                                                        bool expandStrokes = false);
[[nodiscard]] stucanvas::svgx::SvgXDocument createSvgXFromContours(const SvgXFlattenedContours& contours);
[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXMorph(const stucanvas::svgx::SvgXDocument& sourceDoc,
                                          const stucanvas::svgx::SvgXDocument& targetDoc,
                                          const SvgXMorphConfig& config);
[[nodiscard]] stucanvas::svgx::SvgXDocument applySvgXFeatureMorph(const stucanvas::svgx::SvgXDocument& sourceDoc,
                                                 const stucanvas::svgx::SvgXDocument& targetDoc,
                                                 const SvgXFeatureMorphConfig& config);

} // namespace stucanvas::modeling::detail
