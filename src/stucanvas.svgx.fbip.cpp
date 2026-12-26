module;

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

module stucanvas.modeling;

namespace stucanvas::modeling {

SvgX2d SvgX2d::write(this SvgX2d self, double progress, const SvgXWriteAnimationConfig& cfg) {
    self.applyWriteImpl(progress, cfg);
    return self;
}

SvgX2d SvgX2d::warp(this SvgX2d self, const SvgXWarpConfig& cfg) {
    self.applyWarpImpl(cfg);
    return self;
}

SvgX2d SvgX2d::localWarp(this SvgX2d self, const SvgXLocalWarpConfig& cfg) {
    self.applyLocalWarpImpl(cfg);
    return self;
}

SvgX2d SvgX2d::warpRegion(this SvgX2d self, SvgXRegionSelector sel, std::function<Point2d(const SvgXPointSample&)> fn) {
    self.applyWarpRegionImpl(std::move(sel), std::move(fn));
    return self;
}

SvgX2d SvgX2d::morphTo(this SvgX2d self, const SvgX2d& target, const SvgXMorphConfig& cfg) {
    self.applyMorphImpl(target, cfg);
    return self;
}

SvgX2d SvgX2d::featureMorphTo(this SvgX2d self, const SvgX2d& target, const SvgXFeatureMorphConfig& cfg) {
    self.applyFeatureMorphImpl(target, cfg);
    return self;
}

SvgX2d SvgX2d::withVectorArt(this SvgX2d self, std::uint32_t id) {
    self.art_.vectorArtId = id;
    return self;
}

SvgX2d SvgX2d::fromPointCloud(const PointCloud3d& cloud, double pointRadius, stucanvas::svgx::SvgXColor fill) {
    std::vector<Point2d> pts2;
    pts2.reserve(cloud.points().size());
    for (const auto& p : cloud.points()) {
        pts2.push_back({p.x, p.y});
    }
    PointCloud2d c2 = PointCloud2d::fromPoints(std::move(pts2));
    double r = pointRadius;
    stucanvas::svgx::SvgXColor col = fill;
    if (cloud.art().inlineVectorArt.has_value()) {
        const auto& va = *cloud.art().inlineVectorArt;
        if (pointRadius == 2.0 && va.strokeWidthPx > 0.0f) {
            r = static_cast<double>(va.strokeWidthPx) * 0.5;
        }
        if (fill.r == 255 && fill.g == 255 && fill.b == 255 && fill.a == 255) {
            const auto toB = [](float v) -> std::uint8_t {
                const float cl = v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
                return static_cast<std::uint8_t>(cl * 255.0f + 0.5f);
            };
            col = {toB(va.primaryColor[0]), toB(va.primaryColor[1]), toB(va.primaryColor[2]), toB(va.primaryColor[3])};
        }
    }
    return SvgX2d::fromPointCloud(c2, r, col);
}

} // namespace stucanvas::modeling
