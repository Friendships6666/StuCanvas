module;

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <span>
#include <utility>
#include <vector>

module stucanvas.modeling;

#include "vector_fbip_internal.h"

namespace stucanvas::modeling {

using namespace vector_detail;

// ============================================================================
// General-Purpose 2D/3D Vector Modeling & Scientific Viz Factory Extensions
// ============================================================================

namespace {

struct PlaneBasis3d {
    Point3d u{1.0, 0.0, 0.0};
    Point3d v{0.0, 1.0, 0.0};
    Point3d n{0.0, 0.0, 1.0};
};

PlaneBasis3d makePlaneBasis(Point3d normal) noexcept {
    const double len = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    Point3d n = (len > 1e-12) ? Point3d{normal.x / len, normal.y / len, normal.z / len} : Point3d{0.0, 0.0, 1.0};
    // Keep exact +X/+Y orientation for canonical XY plane (normal == +Z)
    if (std::abs(n.x) < 1e-9 && std::abs(n.y) < 1e-9 && n.z > 0.0) {
        return PlaneBasis3d{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    }
    const Point3d ref = (std::abs(n.y) < 0.9) ? Point3d{0.0, 1.0, 0.0} : Point3d{1.0, 0.0, 0.0};
    Point3d u{
        ref.y * n.z - ref.z * n.y,
        ref.z * n.x - ref.x * n.z,
        ref.x * n.y - ref.y * n.x,
    };
    const double uLen = std::sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
    if (uLen > 1e-12) {
        u.x /= uLen; u.y /= uLen; u.z /= uLen;
    }
    Point3d v{
        n.y * u.z - n.z * u.y,
        n.z * u.x - n.x * u.z,
        n.x * u.y - n.y * u.x,
    };
    return PlaneBasis3d{u, v, n};
}

Point3d planePoint(Point3d origin, const PlaneBasis3d& b, double x, double y, double z = 0.0) noexcept {
    return {
        origin.x + b.u.x * x + b.v.x * y + b.n.x * z,
        origin.y + b.u.y * x + b.v.y * y + b.n.y * z,
        origin.z + b.u.z * x + b.v.z * y + b.n.z * z,
    };
}

void appendColoredTri(VectorMesh& vm,
                      Point3d a,
                      Point3d b,
                      Point3d c,
                      Point3d /*n*/,
                      const std::array<float, 4>& col) {
    const auto base = static_cast<std::uint32_t>(vm.positions.size());
    const Point3d pts[3] = {a, b, c};
    for (const auto& p : pts) {
        vm.positions.push_back(p);
        vm.vertexColors.insert(vm.vertexColors.end(), col.begin(), col.end());
    }
    vm.indices.push_back(base);
    vm.indices.push_back(base + 1U);
    vm.indices.push_back(base + 2U);
}

void appendColoredQuad(VectorMesh& vm,
                       Point3d p00,
                       Point3d p10,
                       Point3d p11,
                       Point3d p01,
                       Point3d n,
                       const std::array<float, 4>& col) {
    appendColoredTri(vm, p00, p10, p11, n, col);
    appendColoredTri(vm, p00, p11, p01, n, col);
}

void appendFlatArrowheadSegments(VectorPath3dDesc& pd,
                                 Point3d tip,
                                 Point3d dirUnit,
                                 Point3d planeNormal,
                                 double headLen) {
    Point3d perp{
        planeNormal.y * dirUnit.z - planeNormal.z * dirUnit.y,
        planeNormal.z * dirUnit.x - planeNormal.x * dirUnit.z,
        planeNormal.x * dirUnit.y - planeNormal.y * dirUnit.x,
    };
    const double pLen = std::sqrt(perp.x * perp.x + perp.y * perp.y + perp.z * perp.z);
    if (pLen < 1e-9) {
        return;
    }
    perp.x /= pLen; perp.y /= pLen; perp.z /= pLen;
    const double hw = headLen * 0.45;
    const Point3d left{
        tip.x - dirUnit.x * headLen + perp.x * hw,
        tip.y - dirUnit.y * headLen + perp.y * hw,
        tip.z - dirUnit.z * headLen + perp.z * hw,
    };
    const Point3d right{
        tip.x - dirUnit.x * headLen - perp.x * hw,
        tip.y - dirUnit.y * headLen - perp.y * hw,
        tip.z - dirUnit.z * headLen - perp.z * hw,
    };
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = left});
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = tip});
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = right});
}

VectorMesh makeVertexColorMesh(const stucanvas::art::VectorArtNode& baseStyle, bool unlitDefault = true) {
    VectorMesh vm{};
    vm.style = baseStyle;
    vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    vm.style.primaryColor = {1.0f, 1.0f, 1.0f, baseStyle.primaryColor[3]};
    if (unlitDefault) {
        vm.style.enableLighting = false;
    }
    return vm;
}

} // namespace

Vector Vector::circle(const VectorCircleDesc& desc) {
    constexpr double kTwoPi = 6.28318530717958647692;
    const std::uint32_t segs = std::max(8U, desc.segments);
    const double outerR = std::max(1e-5, desc.radiusMeters);
    const double innerR = std::clamp(desc.innerRadiusMeters, 0.0, outerR * 0.999);
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);

    std::vector<Vector> parts;
    if (desc.filled) {
        VectorAsset asset{};
        VectorMesh vm = makeVertexColorMesh(desc.style, true);
        for (std::uint32_t i = 0; i < segs; ++i) {
            const double a0 = (static_cast<double>(i) / static_cast<double>(segs)) * kTwoPi;
            const double a1 = (static_cast<double>(i + 1U) / static_cast<double>(segs)) * kTwoPi;
            const Point3d o0 = planePoint(desc.centerMeters, basis, outerR * std::cos(a0), outerR * std::sin(a0));
            const Point3d o1 = planePoint(desc.centerMeters, basis, outerR * std::cos(a1), outerR * std::sin(a1));
            if (innerR > 1e-6) {
                const Point3d i0 = planePoint(desc.centerMeters, basis, innerR * std::cos(a0), innerR * std::sin(a0));
                const Point3d i1 = planePoint(desc.centerMeters, basis, innerR * std::cos(a1), innerR * std::sin(a1));
                appendColoredQuad(vm, i0, o0, o1, i1, basis.n, desc.fillColor);
            } else {
                appendColoredTri(vm, desc.centerMeters, o0, o1, basis.n, desc.fillColor);
            }
        }
        asset.meshes.push_back(std::move(vm));
        parts.push_back(Vector(std::move(asset)));
    }

    if (!desc.filled || desc.showOutline || desc.spokeCount > 0U) {
        VectorPath3dDesc pd{};
        pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.strokeColor), .strokeWidth = desc.strokeWidthPx};
        if (!desc.filled || desc.showOutline) {
            for (std::uint32_t i = 0; i <= segs; ++i) {
                const double a = (static_cast<double>(i) / static_cast<double>(segs)) * kTwoPi;
                const Point3d p = planePoint(desc.centerMeters, basis, outerR * std::cos(a), outerR * std::sin(a), 1e-4);
                pd.segments.push_back(VectorPathSegment{
                    .verb = (i == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
                    .p0 = p,
                });
            }
            if (innerR > 1e-6) {
                for (std::uint32_t i = 0; i <= segs; ++i) {
                    const double a = (static_cast<double>(i) / static_cast<double>(segs)) * kTwoPi;
                    const Point3d p = planePoint(desc.centerMeters, basis, innerR * std::cos(a), innerR * std::sin(a), 1e-4);
                    pd.segments.push_back(VectorPathSegment{
                        .verb = (i == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
                        .p0 = p,
                    });
                }
            }
        }
        if (desc.spokeCount > 0U) {
            const double baseRad = desc.spokeAngleDeg * (3.14159265358979323846 / 180.0);
            for (std::uint32_t s = 0; s < desc.spokeCount; ++s) {
                const double a = baseRad + (static_cast<double>(s) / static_cast<double>(desc.spokeCount)) * kTwoPi;
                const Point3d p0 = planePoint(desc.centerMeters, basis, 0.0, 0.0, 2e-4);
                const Point3d p1 = planePoint(desc.centerMeters, basis, outerR * std::cos(a), outerR * std::sin(a), 2e-4);
                pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = p0});
                pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = p1});
            }
        }
        if (!pd.segments.empty()) {
            parts.push_back(Vector::fromVectorPath(pd));
        }
    }
    return Vector::merge(parts);
}

Vector Vector::arc(const VectorArcDesc& desc) {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const std::uint32_t segs = std::max(4U, desc.segments);
    const double r = std::max(1e-5, desc.radiusMeters);
    const double a0 = desc.startAngleDeg * kDeg2Rad;
    const double a1 = desc.endAngleDeg * kDeg2Rad;
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);

    VectorPath3dDesc pd{};
    pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.color), .strokeWidth = desc.strokeWidthPx};
    for (std::uint32_t i = 0; i <= segs; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segs);
        const double a = a0 + (a1 - a0) * t;
        const Point3d p = planePoint(desc.centerMeters, basis, r * std::cos(a), r * std::sin(a));
        pd.segments.push_back(VectorPathSegment{
            .verb = (i == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
            .p0 = p,
        });
    }
    const double sign = (a1 >= a0) ? 1.0 : -1.0;
    if (desc.arrowEnd && std::abs(a1 - a0) > 1e-4) {
        const Point3d tip = planePoint(desc.centerMeters, basis, r * std::cos(a1), r * std::sin(a1));
        const Point3d tan{
            (-std::sin(a1) * basis.u.x + std::cos(a1) * basis.v.x) * sign,
            (-std::sin(a1) * basis.u.y + std::cos(a1) * basis.v.y) * sign,
            (-std::sin(a1) * basis.u.z + std::cos(a1) * basis.v.z) * sign,
        };
        appendFlatArrowheadSegments(pd, tip, tan, basis.n, std::max(1e-4, desc.arrowHeadLengthMeters));
    }
    if (desc.arrowStart && std::abs(a1 - a0) > 1e-4) {
        const Point3d tip = planePoint(desc.centerMeters, basis, r * std::cos(a0), r * std::sin(a0));
        const Point3d tan{
            (std::sin(a0) * basis.u.x - std::cos(a0) * basis.v.x) * sign,
            (std::sin(a0) * basis.u.y - std::cos(a0) * basis.v.y) * sign,
            (std::sin(a0) * basis.u.z - std::cos(a0) * basis.v.z) * sign,
        };
        appendFlatArrowheadSegments(pd, tip, tan, basis.n, std::max(1e-4, desc.arrowHeadLengthMeters));
    }
    return Vector::fromVectorPath(pd);
}

Vector Vector::rect(const VectorRectDesc& desc) {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const double hw = std::max(1e-5, desc.widthMeters * 0.5);
    const double hh = std::max(1e-5, desc.heightMeters * 0.5);
    const double cr = std::clamp(desc.cornerRadiusMeters, 0.0, std::min(hw, hh) * 0.99);
    const double rad = desc.angleDeg * kDeg2Rad;
    const double c = std::cos(rad), s = std::sin(rad);
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);

    std::vector<std::array<double, 2>> localPts;
    if (cr <= 1e-5) {
        localPts = {{-hw, -hh}, {hw, -hh}, {hw, hh}, {-hw, hh}};
    } else {
        constexpr int kCornerSegs = 6;
        const std::array<std::array<double, 3>, 4> corners{{
            {hw - cr, hh - cr, 0.0},
            {-hw + cr, hh - cr, 1.5707963267948966},
            {-hw + cr, -hh + cr, 3.1415926535897932},
            {hw - cr, -hh + cr, 4.7123889803846899},
        }};
        for (const auto& corner : corners) {
            for (int i = 0; i <= kCornerSegs; ++i) {
                const double a = corner[2] + (static_cast<double>(i) / static_cast<double>(kCornerSegs)) * 1.5707963267948966;
                localPts.push_back({corner[0] + cr * std::cos(a), corner[1] + cr * std::sin(a)});
            }
        }
    }

    std::vector<Point3d> worldPts;
    worldPts.reserve(localPts.size());
    for (const auto& p : localPts) {
        const double rx = p[0] * c - p[1] * s;
        const double ry = p[0] * s + p[1] * c;
        worldPts.push_back(planePoint(desc.centerMeters, basis, rx, ry));
    }

    return Vector::polygon(VectorPolygonDesc{
        .verticesMeters = std::move(worldPts),
        .centerMeters = desc.centerMeters,
        .normal = desc.normal,
        .filled = desc.filled,
        .showOutline = !desc.filled || desc.showOutline,
        .strokeWidthPx = desc.strokeWidthPx,
        .fillColor = desc.fillColor,
        .strokeColor = desc.strokeColor,
        .style = desc.style,
    });
}

Vector Vector::polygon(const VectorPolygonDesc& desc) {
    constexpr double kTwoPi = 6.28318530717958647692;
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);
    std::vector<Point3d> verts = desc.verticesMeters;
    if (verts.empty()) {
        const std::uint32_t sides = std::max(3U, desc.sides);
        const double r = std::max(1e-5, desc.radiusMeters);
        const double baseRad = desc.angleDeg * (3.14159265358979323846 / 180.0);
        verts.reserve(sides);
        for (std::uint32_t i = 0; i < sides; ++i) {
            const double a = baseRad + (static_cast<double>(i) / static_cast<double>(sides)) * kTwoPi;
            verts.push_back(planePoint(desc.centerMeters, basis, r * std::cos(a), r * std::sin(a)));
        }
    }
    if (verts.size() < 3U) {
        return Vector{};
    }

    Point3d centroid{0.0, 0.0, 0.0};
    for (const auto& p : verts) {
        centroid.x += p.x; centroid.y += p.y; centroid.z += p.z;
    }
    const double invN = 1.0 / static_cast<double>(verts.size());
    centroid.x *= invN; centroid.y *= invN; centroid.z *= invN;

    std::vector<Vector> parts;
    if (desc.filled) {
        VectorAsset asset{};
        VectorMesh vm = makeVertexColorMesh(desc.style, true);
        for (std::size_t i = 0; i < verts.size(); ++i) {
            appendColoredTri(vm, centroid, verts[i], verts[(i + 1U) % verts.size()], basis.n, desc.fillColor);
        }
        asset.meshes.push_back(std::move(vm));
        parts.push_back(Vector(std::move(asset)));
    }
    if (desc.showOutline || !desc.filled) {
        VectorPath3dDesc pd{};
        pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.strokeColor), .strokeWidth = desc.strokeWidthPx};
        for (std::size_t i = 0; i <= verts.size(); ++i) {
            const auto& p = verts[i % verts.size()];
            pd.segments.push_back(VectorPathSegment{
                .verb = (i == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
                .p0 = {p.x + basis.n.x * 1e-4, p.y + basis.n.y * 1e-4, p.z + basis.n.z * 1e-4},
            });
        }
        parts.push_back(Vector::fromVectorPath(pd));
    }
    return Vector::merge(parts);
}

Vector Vector::line(const VectorLineDesc& desc) {
    const double dx = desc.endMeters.x - desc.startMeters.x;
    const double dy = desc.endMeters.y - desc.startMeters.y;
    const double dz = desc.endMeters.z - desc.startMeters.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-9) {
        return Vector{};
    }
    const Point3d dir{dx / len, dy / len, dz / len};
    const Point3d normal = (std::abs(dir.z) < 0.9) ? Point3d{0.0, 0.0, 1.0} : Point3d{0.0, 1.0, 0.0};

    VectorPath3dDesc pd{};
    pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.color), .strokeWidth = desc.strokeWidthPx};
    if (!desc.dashed) {
        pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = desc.startMeters});
        pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = desc.endMeters});
    } else {
        const double dash = std::max(1e-4, desc.dashLengthMeters);
        const double gap = std::max(1e-4, desc.gapLengthMeters);
        for (double s = 0.0; s < len; s += dash + gap) {
            const double s1 = std::min(len, s + dash);
            pd.segments.push_back(VectorPathSegment{
                .verb = VectorPathVerb::MoveTo,
                .p0 = {desc.startMeters.x + dir.x * s, desc.startMeters.y + dir.y * s, desc.startMeters.z + dir.z * s},
            });
            pd.segments.push_back(VectorPathSegment{
                .verb = VectorPathVerb::LineTo,
                .p0 = {desc.startMeters.x + dir.x * s1, desc.startMeters.y + dir.y * s1, desc.startMeters.z + dir.z * s1},
            });
        }
    }
    if (desc.arrowEnd) {
        appendFlatArrowheadSegments(pd, desc.endMeters, dir, normal, std::min(desc.arrowHeadLengthMeters, len * 0.45));
    }
    if (desc.arrowStart) {
        appendFlatArrowheadSegments(pd, desc.startMeters, {-dir.x, -dir.y, -dir.z}, normal, std::min(desc.arrowHeadLengthMeters, len * 0.45));
    }
    return Vector::fromVectorPath(pd);
}

Vector Vector::spring(const VectorSpringDesc& desc) {
    const double dx = desc.endMeters.x - desc.startMeters.x;
    const double dy = desc.endMeters.y - desc.startMeters.y;
    const double dz = desc.endMeters.z - desc.startMeters.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-6) {
        return Vector{};
    }
    const Point3d axis{dx / len, dy / len, dz / len};
    const PlaneBasis3d basis = makePlaneBasis(axis);
    // For 2D zigzag, align perpendicular with cross(planeNormal, axis)
    Point3d perp{
        desc.planeNormal.y * axis.z - desc.planeNormal.z * axis.y,
        desc.planeNormal.z * axis.x - desc.planeNormal.x * axis.z,
        desc.planeNormal.x * axis.y - desc.planeNormal.y * axis.x,
    };
    const double pLen = std::sqrt(perp.x * perp.x + perp.y * perp.y + perp.z * perp.z);
    if (pLen > 1e-9) {
        perp.x /= pLen; perp.y /= pLen; perp.z /= pLen;
    } else {
        perp = basis.u;
    }

    const double lead = std::clamp(desc.leadLengthMeters, 0.0, len * 0.35);
    const double bodyLen = std::max(1e-5, len - 2.0 * lead);
    const std::uint32_t coils = std::max(1U, desc.coils);
    const double r = std::max(1e-4, desc.radiusMeters);

    VectorPath3dDesc pd{};
    pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.color), .strokeWidth = desc.strokeWidthPx};
    auto pushPt = [&](Point3d p, bool move) {
        pd.segments.push_back(VectorPathSegment{.verb = move ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo, .p0 = p});
    };
    pushPt(desc.startMeters, true);
    pushPt({desc.startMeters.x + axis.x * lead, desc.startMeters.y + axis.y * lead, desc.startMeters.z + axis.z * lead}, false);

    if (!desc.helical3d) {
        const std::uint32_t halfCoils = coils * 2U;
        for (std::uint32_t i = 0; i < halfCoils; ++i) {
            const double s = lead + bodyLen * ((static_cast<double>(i) + 0.5) / static_cast<double>(halfCoils));
            const double sign = (i % 2U == 0U) ? 1.0 : -1.0;
            pushPt({
                desc.startMeters.x + axis.x * s + perp.x * (r * sign),
                desc.startMeters.y + axis.y * s + perp.y * (r * sign),
                desc.startMeters.z + axis.z * s + perp.z * (r * sign),
            }, false);
        }
    } else {
        const std::uint32_t samples = coils * 16U;
        constexpr double kTwoPi = 6.28318530717958647692;
        for (std::uint32_t i = 1; i <= samples; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(samples);
            const double s = lead + bodyLen * t;
            const double a = t * static_cast<double>(coils) * kTwoPi;
            const double env = std::sin(std::clamp(t * 10.0, 0.0, 1.0) * 1.5707963267948966)
                             * std::sin(std::clamp((1.0 - t) * 10.0, 0.0, 1.0) * 1.5707963267948966);
            pushPt({
                desc.startMeters.x + axis.x * s + (basis.u.x * std::cos(a) + basis.v.x * std::sin(a)) * (r * env),
                desc.startMeters.y + axis.y * s + (basis.u.y * std::cos(a) + basis.v.y * std::sin(a)) * (r * env),
                desc.startMeters.z + axis.z * s + (basis.u.z * std::cos(a) + basis.v.z * std::sin(a)) * (r * env),
            }, false);
        }
    }
    pushPt({desc.endMeters.x - axis.x * lead, desc.endMeters.y - axis.y * lead, desc.endMeters.z - axis.z * lead}, false);
    pushPt(desc.endMeters, false);
    return Vector::fromVectorPath(pd);
}

Vector Vector::torsionSpring(const VectorTorsionSpringDesc& desc) {
    constexpr double kTwoPi = 6.28318530717958647692;
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);
    const std::uint32_t n = std::max(16U, desc.samples);
    const double baseRad = desc.startAngleDeg * (3.14159265358979323846 / 180.0);

    VectorPath3dDesc pd{};
    pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.color), .strokeWidth = desc.strokeWidthPx};
    for (std::uint32_t i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        const double r = desc.innerRadiusMeters + (desc.outerRadiusMeters - desc.innerRadiusMeters) * t;
        const double a = baseRad + t * desc.turns * kTwoPi;
        const Point3d p = planePoint(desc.centerMeters, basis, r * std::cos(a), r * std::sin(a));
        pd.segments.push_back(VectorPathSegment{
            .verb = (i == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
            .p0 = p,
        });
    }
    return Vector::fromVectorPath(pd);
}

Vector Vector::dimension(const VectorDimensionDesc& desc) {
    const double dx = desc.endMeters.x - desc.startMeters.x;
    const double dy = desc.endMeters.y - desc.startMeters.y;
    const double dz = desc.endMeters.z - desc.startMeters.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-6) {
        return Vector{};
    }
    const Point3d dir{dx / len, dy / len, dz / len};
    Point3d perp{
        desc.normal.y * dir.z - desc.normal.z * dir.y,
        desc.normal.z * dir.x - desc.normal.x * dir.z,
        desc.normal.x * dir.y - desc.normal.y * dir.x,
    };
    const double pLen = std::sqrt(perp.x * perp.x + perp.y * perp.y + perp.z * perp.z);
    if (pLen > 1e-9) {
        perp.x /= pLen; perp.y /= pLen; perp.z /= pLen;
    }

    const Point3d a{
        desc.startMeters.x + perp.x * desc.offsetMeters,
        desc.startMeters.y + perp.y * desc.offsetMeters,
        desc.startMeters.z + perp.z * desc.offsetMeters,
    };
    const Point3d b{
        desc.endMeters.x + perp.x * desc.offsetMeters,
        desc.endMeters.y + perp.y * desc.offsetMeters,
        desc.endMeters.z + perp.z * desc.offsetMeters,
    };

    VectorPath3dDesc pd{};
    pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.color), .strokeWidth = desc.strokeWidthPx};
    // Main dimension line + extension ticks
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = a});
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = b});
    const double ext = desc.tickLengthMeters * 0.5;
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = desc.startMeters});
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {a.x + perp.x * ext, a.y + perp.y * ext, a.z + perp.z * ext}});
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = desc.endMeters});
    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {b.x + perp.x * ext, b.y + perp.y * ext, b.z + perp.z * ext}});
    appendFlatArrowheadSegments(pd, b, dir, desc.normal, std::min(desc.arrowHeadLengthMeters, len * 0.35));
    appendFlatArrowheadSegments(pd, a, {-dir.x, -dir.y, -dir.z}, desc.normal, std::min(desc.arrowHeadLengthMeters, len * 0.35));
    return Vector::fromVectorPath(pd);
}

Vector Vector::planeGrid(const VectorPlaneGridDesc& desc) {
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);
    const double step = std::max(1e-4, desc.minorStepMeters);
    const int nx = static_cast<int>(std::floor(desc.halfWidthMeters / step));
    const int ny = static_cast<int>(std::floor(desc.halfHeightMeters / step));
    const int majorEvery = static_cast<int>(std::max(1U, desc.majorEvery));

    VectorPath3dDesc minorPd{};
    minorPd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.minorColor), .strokeWidth = desc.minorStrokeWidthPx};
    VectorPath3dDesc majorPd{};
    majorPd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(desc.majorColor), .strokeWidth = desc.majorStrokeWidthPx};

    for (int ix = -nx; ix <= nx; ++ix) {
        const double x = static_cast<double>(ix) * step;
        auto& dst = (ix % majorEvery == 0) ? majorPd : minorPd;
        dst.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = planePoint(desc.centerMeters, basis, x, -desc.halfHeightMeters)});
        dst.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = planePoint(desc.centerMeters, basis, x, desc.halfHeightMeters)});
    }
    for (int iy = -ny; iy <= ny; ++iy) {
        const double y = static_cast<double>(iy) * step;
        auto& dst = (iy % majorEvery == 0) ? majorPd : minorPd;
        dst.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = planePoint(desc.centerMeters, basis, -desc.halfWidthMeters, y)});
        dst.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = planePoint(desc.centerMeters, basis, desc.halfWidthMeters, y)});
    }

    std::vector<Vector> parts;
    if (!minorPd.segments.empty()) parts.push_back(Vector::fromVectorPath(minorPd));
    if (!majorPd.segments.empty()) parts.push_back(Vector::fromVectorPath(majorPd));
    return Vector::merge(parts);
}

Vector Vector::vectorArrows(const VectorArrowBatchDesc& desc) {
    if (desc.arrows.empty()) {
        return Vector{};
    }
    if (desc.flat2d) {
        std::vector<Vector> parts;
        parts.reserve(desc.arrows.size());
        for (const auto& item : desc.arrows) {
            parts.push_back(Vector::line(VectorLineDesc{
                .startMeters = item.startMeters,
                .endMeters = item.endMeters,
                .arrowEnd = true,
                .arrowHeadLengthMeters = desc.headLengthMeters,
                .strokeWidthPx = desc.flatStrokeWidthPx,
                .color = item.color.value_or(desc.defaultColor),
            }));
        }
        return Vector::merge(parts);
    }

    VectorAsset asset{};
    VectorMesh vm = makeVertexColorMesh(desc.style, false);
    if (vm.style.shadingMode == stucanvas::art::VectorShadingMode::TwoSided) {
        vm.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
    }
    for (const auto& item : desc.arrows) {
        const auto col = item.color.value_or(desc.defaultColor);
        appendArrowToMesh(vm, item.startMeters, item.endMeters,
                          desc.shaftRadiusMeters, desc.headRadiusMeters, desc.headLengthMeters,
                          std::max(6U, desc.radialSegments), &col);
    }
    if (!vm.indices.empty()) {
        asset.meshes.push_back(std::move(vm));
    }
    return Vector(std::move(asset));
}

Vector Vector::heatmap2d(const VectorHeatmap2dDesc& desc) {
    if (desc.rows == 0U || desc.cols == 0U || desc.values.size() < static_cast<std::size_t>(desc.rows) * desc.cols) {
        return Vector{};
    }
    const auto [minIt, maxIt] = std::minmax_element(desc.values.begin(), desc.values.begin() + static_cast<std::ptrdiff_t>(desc.rows * desc.cols));
    const double vMin = *minIt;
    const double vSpan = std::max(1e-9, *maxIt - vMin);
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);
    const double cellW = desc.widthMeters / static_cast<double>(desc.cols);
    const double cellH = desc.heightMeters / static_cast<double>(desc.rows);

    VectorAsset asset{};
    VectorMesh vm = makeVertexColorMesh(desc.style, true);
    VectorPath3dDesc gridPd{};
    gridPd.style = VectorPathStyle{.stroke = stucanvas::svgx::SvgXColor{255, 255, 255, 55}, .strokeWidth = 1.0};

    for (std::uint32_t r = 0; r < desc.rows; ++r) {
        for (std::uint32_t c = 0; c < desc.cols; ++c) {
            const double val = desc.values[static_cast<std::size_t>(r) * desc.cols + c];
            const float t = static_cast<float>((val - vMin) / vSpan);
            const auto col = sampleVectorColormap(desc.colormap, t, desc.style);
            const double x0 = static_cast<double>(c) * cellW;
            const double y0 = static_cast<double>(r) * cellH;
            const Point3d p00 = planePoint(desc.originMeters, basis, x0, y0);
            const Point3d p10 = planePoint(desc.originMeters, basis, x0 + cellW, y0);
            const Point3d p11 = planePoint(desc.originMeters, basis, x0 + cellW, y0 + cellH);
            const Point3d p01 = planePoint(desc.originMeters, basis, x0, y0 + cellH);
            appendColoredQuad(vm, p00, p10, p11, p01, basis.n, col);
        }
    }
    asset.meshes.push_back(std::move(vm));
    Vector out(std::move(asset));

    if (desc.showGridLines) {
        for (std::uint32_t c = 0; c <= desc.cols; ++c) {
            const double x = static_cast<double>(c) * cellW;
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = planePoint(desc.originMeters, basis, x, 0.0, 2e-4)});
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = planePoint(desc.originMeters, basis, x, desc.heightMeters, 2e-4)});
        }
        for (std::uint32_t r = 0; r <= desc.rows; ++r) {
            const double y = static_cast<double>(r) * cellH;
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = planePoint(desc.originMeters, basis, 0.0, y, 2e-4)});
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = planePoint(desc.originMeters, basis, desc.widthMeters, y, 2e-4)});
        }
        out = std::move(out).mergeWith(Vector::fromVectorPath(gridPd));
    }
    return out;
}

Vector Vector::contourPlot2d(const VectorContourPlot2dDesc& desc) {
    if (desc.rows < 2U || desc.cols < 2U || desc.values.size() < static_cast<std::size_t>(desc.rows) * desc.cols) {
        return Vector{};
    }
    const auto [minIt, maxIt] = std::minmax_element(desc.values.begin(), desc.values.begin() + static_cast<std::ptrdiff_t>(desc.rows * desc.cols));
    const double vMin = *minIt;
    const double vMax = *maxIt;
    const double vSpan = std::max(1e-9, vMax - vMin);

    std::vector<double> levels = desc.explicitLevels;
    if (levels.empty()) {
        const std::uint32_t nLvl = std::max(1U, desc.levelCount);
        levels.reserve(nLvl);
        for (std::uint32_t i = 0; i < nLvl; ++i) {
            levels.push_back(vMin + vSpan * (static_cast<double>(i + 1U) / static_cast<double>(nLvl + 1U)));
        }
    }

    const PlaneBasis3d basis = makePlaneBasis(desc.normal);
    const double dx = desc.widthMeters / static_cast<double>(desc.cols - 1U);
    const double dy = desc.heightMeters / static_cast<double>(desc.rows - 1U);

    std::vector<Vector> parts;
    for (const double iso : levels) {
        const float tCol = static_cast<float>(std::clamp((iso - vMin) / vSpan, 0.0, 1.0));
        const auto col = sampleVectorColormap(desc.colormap, tCol, desc.style);
        VectorPath3dDesc pd{};
        pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(col), .strokeWidth = desc.strokeWidthPx};

        for (std::uint32_t r = 0; r + 1U < desc.rows; ++r) {
            for (std::uint32_t c = 0; c + 1U < desc.cols; ++c) {
                const double v00 = desc.values[static_cast<std::size_t>(r) * desc.cols + c];
                const double v10 = desc.values[static_cast<std::size_t>(r) * desc.cols + c + 1U];
                const double v11 = desc.values[static_cast<std::size_t>(r + 1U) * desc.cols + c + 1U];
                const double v01 = desc.values[static_cast<std::size_t>(r + 1U) * desc.cols + c];

                const double x0 = static_cast<double>(c) * dx;
                const double y0 = static_cast<double>(r) * dy;

                std::array<Point3d, 4> hits{};
                std::size_t hitCount = 0U;
                auto checkEdge = [&](double va, double vb, double xa, double ya, double xb, double yb) {
                    if ((va < iso && vb >= iso) || (vb < iso && va >= iso)) {
                        const double f = (iso - va) / (vb - va);
                        if (hitCount < 4U) {
                            hits[hitCount++] = planePoint(desc.originMeters, basis, xa + (xb - xa) * f, ya + (yb - ya) * f);
                        }
                    }
                };
                checkEdge(v00, v10, x0, y0, x0 + dx, y0);
                checkEdge(v10, v11, x0 + dx, y0, x0 + dx, y0 + dy);
                checkEdge(v11, v01, x0 + dx, y0 + dy, x0, y0 + dy);
                checkEdge(v01, v00, x0, y0 + dy, x0, y0);

                if (hitCount >= 2U) {
                    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = hits[0]});
                    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = hits[1]});
                }
                if (hitCount == 4U) {
                    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = hits[2]});
                    pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = hits[3]});
                }
            }
        }
        if (!pd.segments.empty()) {
            parts.push_back(Vector::fromVectorPath(pd));
        }
    }
    return Vector::merge(parts);
}

Vector Vector::histogram(const VectorHistogramDesc& desc) {
    if (desc.samples.empty()) {
        return Vector{};
    }
    const std::uint32_t bins = std::max(1U, desc.binCount);
    const auto [minIt, maxIt] = std::minmax_element(desc.samples.begin(), desc.samples.end());
    const double lo = *minIt;
    const double span = std::max(1e-9, *maxIt - lo);

    std::vector<std::uint32_t> counts(bins, 0U);
    std::uint32_t maxCount = 1U;
    for (double s : desc.samples) {
        const double u = std::clamp((s - lo) / span, 0.0, 0.999999);
        const auto idx = static_cast<std::uint32_t>(u * static_cast<double>(bins));
        counts[idx] += 1U;
        maxCount = std::max(maxCount, counts[idx]);
    }

    const double stepW = desc.widthMeters / static_cast<double>(bins);
    const double barW = stepW * (1.0 - std::clamp(desc.gapRatio, 0.0, 0.8));

    VectorAsset asset{};
    VectorMesh vm = makeVertexColorMesh(desc.style, desc.depthMeters <= 1e-6);
    if (desc.depthMeters > 1e-6 && vm.style.shadingMode == stucanvas::art::VectorShadingMode::TwoSided) {
        vm.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
    }

    for (std::uint32_t b = 0; b < bins; ++b) {
        const double frac = static_cast<double>(counts[b]) / static_cast<double>(maxCount);
        const double h = std::max(1e-4, frac * desc.maxHeightMeters);
        const double x0 = desc.originMeters.x + static_cast<double>(b) * stepW + (stepW - barW) * 0.5;
        const double y0 = desc.originMeters.y;
        const double z0 = desc.originMeters.z;
        const auto col = sampleVectorColormap(desc.colormap, static_cast<float>(frac), desc.style);
        if (desc.depthMeters <= 1e-6) {
            appendColoredQuad(vm, {x0, y0, z0}, {x0 + barW, y0, z0}, {x0 + barW, y0 + h, z0}, {x0, y0 + h, z0}, {0.0, 0.0, 1.0}, col);
        } else {
            appendBoxToMesh(vm, {x0, y0, z0 - desc.depthMeters * 0.5}, {x0 + barW, y0 + h, z0 + desc.depthMeters * 0.5}, col);
        }
    }
    asset.meshes.push_back(std::move(vm));
    Vector out(std::move(asset));

    if (desc.showAxes) {
        VectorPath3dDesc ax{};
        ax.style = VectorPathStyle{.stroke = stucanvas::svgx::SvgXColor{160, 195, 235, 220}, .strokeWidth = 2.0};
        ax.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = desc.originMeters});
        ax.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {desc.originMeters.x + desc.widthMeters, desc.originMeters.y, desc.originMeters.z}});
        ax.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = desc.originMeters});
        ax.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {desc.originMeters.x, desc.originMeters.y + desc.maxHeightMeters, desc.originMeters.z}});
        out = std::move(out).mergeWith(Vector::fromVectorPath(ax));
    }
    return out;
}

Vector Vector::boxPlot(const VectorBoxPlotDesc& desc) {
    if (desc.groups.empty()) {
        return Vector{};
    }
    double gMin = 1e30, gMax = -1e30;
    for (const auto& grp : desc.groups) {
        for (double v : grp) {
            gMin = std::min(gMin, v);
            gMax = std::max(gMax, v);
        }
    }
    if (gMin > gMax) {
        return Vector{};
    }
    const double span = std::max(1e-9, gMax - gMin);
    const double stepW = desc.widthMeters / static_cast<double>(desc.groups.size());
    const double boxW = stepW * std::clamp(desc.boxWidthRatio, 0.1, 0.85);

    auto quantile = [](const std::vector<double>& sorted, double q) -> double {
        if (sorted.empty()) return 0.0;
        const double pos = std::clamp(q, 0.0, 1.0) * static_cast<double>(sorted.size() - 1U);
        const auto lo = static_cast<std::size_t>(std::floor(pos));
        const auto hi = std::min(sorted.size() - 1U, lo + 1U);
        const double frac = pos - static_cast<double>(lo);
        return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
    };

    VectorAsset asset{};
    VectorMesh vm = makeVertexColorMesh(desc.style, true);
    VectorPath3dDesc whiskers{};
    whiskers.style = VectorPathStyle{.stroke = stucanvas::svgx::SvgXColor{235, 245, 255, 235}, .strokeWidth = desc.strokeWidthPx};

    for (std::size_t i = 0; i < desc.groups.size(); ++i) {
        if (desc.groups[i].empty()) continue;
        std::vector<double> s = desc.groups[i];
        std::sort(s.begin(), s.end());
        const double vLo = s.front();
        const double vQ1 = quantile(s, 0.25);
        const double vMed = quantile(s, 0.50);
        const double vQ3 = quantile(s, 0.75);
        const double vHi = s.back();

        auto mapY = [&](double v) { return desc.originMeters.y + ((v - gMin) / span) * desc.heightMeters; };
        const double xc = desc.originMeters.x + (static_cast<double>(i) + 0.5) * stepW;
        const double z = desc.originMeters.z;
        const double yLo = mapY(vLo), yQ1 = mapY(vQ1), yMed = mapY(vMed), yQ3 = mapY(vQ3), yHi = mapY(vHi);

        const float tCol = (desc.groups.size() > 1U) ? static_cast<float>(i) / static_cast<float>(desc.groups.size() - 1U) : 0.5f;
        const auto col = sampleVectorColormap(desc.colormap, tCol, desc.style);
        appendColoredQuad(vm, {xc - boxW * 0.5, yQ1, z}, {xc + boxW * 0.5, yQ1, z},
                          {xc + boxW * 0.5, yQ3, z}, {xc - boxW * 0.5, yQ3, z}, {0.0, 0.0, 1.0}, col);

        const double capW = boxW * 0.35;
        auto pushSeg = [&](Point3d a, Point3d b) {
            whiskers.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = a});
            whiskers.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = b});
        };
        pushSeg({xc, yLo, z + 2e-4}, {xc, yQ1, z + 2e-4});
        pushSeg({xc, yQ3, z + 2e-4}, {xc, yHi, z + 2e-4});
        pushSeg({xc - capW, yLo, z + 2e-4}, {xc + capW, yLo, z + 2e-4});
        pushSeg({xc - capW, yHi, z + 2e-4}, {xc + capW, yHi, z + 2e-4});
        pushSeg({xc - boxW * 0.5, yMed, z + 3e-4}, {xc + boxW * 0.5, yMed, z + 3e-4});
    }

    asset.meshes.push_back(std::move(vm));
    return Vector(std::move(asset)).mergeWith(Vector::fromVectorPath(whiskers));
}

Vector Vector::polarPlot(const VectorPolarPlotDesc& desc) {
    constexpr double kTwoPi = 6.28318530717958647692;
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);
    double maxR = desc.maxDataRadius;
    if (maxR <= 0.0) {
        maxR = 1e-6;
        for (const auto& s : desc.series) {
            for (double r : s.radii) {
                maxR = std::max(maxR, std::abs(r));
            }
        }
    }

    std::vector<Vector> parts;
    if (desc.showGrid) {
        VectorPath3dDesc gridPd{};
        gridPd.style = VectorPathStyle{.stroke = stucanvas::svgx::SvgXColor{95, 130, 175, 130}, .strokeWidth = 1.2};
        const std::uint32_t rings = std::max(1U, desc.rings);
        for (std::uint32_t ri = 1; ri <= rings; ++ri) {
            const double rr = desc.maxRadiusMeters * (static_cast<double>(ri) / static_cast<double>(rings));
            for (std::uint32_t seg = 0; seg <= 64U; ++seg) {
                const double a = (static_cast<double>(seg) / 64.0) * kTwoPi;
                gridPd.segments.push_back(VectorPathSegment{
                    .verb = (seg == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
                    .p0 = planePoint(desc.centerMeters, basis, rr * std::cos(a), rr * std::sin(a), -1e-4),
                });
            }
        }
        for (std::uint32_t sp = 0; sp < desc.spokes; ++sp) {
            const double a = (static_cast<double>(sp) / static_cast<double>(desc.spokes)) * kTwoPi;
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = planePoint(desc.centerMeters, basis, 0.0, 0.0, -1e-4)});
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = planePoint(desc.centerMeters, basis, desc.maxRadiusMeters * std::cos(a), desc.maxRadiusMeters * std::sin(a), -1e-4)});
        }
        parts.push_back(Vector::fromVectorPath(gridPd));
    }

    for (const auto& s : desc.series) {
        const std::size_t n = std::min(s.anglesRad.size(), s.radii.size());
        if (n < 2U) continue;
        VectorPath3dDesc pd{};
        pd.style = VectorPathStyle{.stroke = rgbaFloatToSvgX(s.color), .strokeWidth = s.strokeWidthPx};
        const std::size_t total = s.closed ? (n + 1U) : n;
        for (std::size_t i = 0; i < total; ++i) {
            const std::size_t idx = i % n;
            const double rr = (s.radii[idx] / maxR) * desc.maxRadiusMeters;
            const double a = s.anglesRad[idx];
            pd.segments.push_back(VectorPathSegment{
                .verb = (i == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
                .p0 = planePoint(desc.centerMeters, basis, rr * std::cos(a), rr * std::sin(a), 1e-4),
            });
        }
        parts.push_back(Vector::fromVectorPath(pd));
    }
    return Vector::merge(parts);
}

Vector Vector::radarChart(const VectorRadarChartDesc& desc) {
    constexpr double kTwoPi = 6.28318530717958647692;
    std::size_t axesCount = 0U;
    for (const auto& s : desc.series) {
        axesCount = std::max(axesCount, s.values.size());
    }
    if (axesCount < 3U) {
        return Vector{};
    }
    const PlaneBasis3d basis = makePlaneBasis(desc.normal);
    const double maxV = std::max(1e-6, desc.maxValue);
    std::vector<Vector> parts;

    if (desc.showGrid) {
        VectorPath3dDesc gridPd{};
        gridPd.style = VectorPathStyle{.stroke = stucanvas::svgx::SvgXColor{100, 138, 185, 135}, .strokeWidth = 1.2};
        const std::uint32_t rings = std::max(1U, desc.rings);
        for (std::uint32_t ri = 1; ri <= rings; ++ri) {
            const double rr = desc.radiusMeters * (static_cast<double>(ri) / static_cast<double>(rings));
            for (std::size_t k = 0; k <= axesCount; ++k) {
                const double a = 1.5707963267948966 + (static_cast<double>(k % axesCount) / static_cast<double>(axesCount)) * kTwoPi;
                gridPd.segments.push_back(VectorPathSegment{
                    .verb = (k == 0U) ? VectorPathVerb::MoveTo : VectorPathVerb::LineTo,
                    .p0 = planePoint(desc.centerMeters, basis, rr * std::cos(a), rr * std::sin(a), -1e-4),
                });
            }
        }
        for (std::size_t k = 0; k < axesCount; ++k) {
            const double a = 1.5707963267948966 + (static_cast<double>(k) / static_cast<double>(axesCount)) * kTwoPi;
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = planePoint(desc.centerMeters, basis, 0.0, 0.0, -1e-4)});
            gridPd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = planePoint(desc.centerMeters, basis, desc.radiusMeters * std::cos(a), desc.radiusMeters * std::sin(a), -1e-4)});
        }
        parts.push_back(Vector::fromVectorPath(gridPd));
    }

    for (std::size_t si = 0; si < desc.series.size(); ++si) {
        const auto& s = desc.series[si];
        if (s.values.size() < 3U) continue;
        std::vector<Point3d> verts;
        verts.reserve(axesCount);
        const double zOff = 1e-4 * static_cast<double>(si + 1U);
        for (std::size_t k = 0; k < axesCount; ++k) {
            const double v = (k < s.values.size()) ? s.values[k] : 0.0;
            const double rr = std::clamp(v / maxV, 0.0, 1.0) * desc.radiusMeters;
            const double a = 1.5707963267948966 + (static_cast<double>(k) / static_cast<double>(axesCount)) * kTwoPi;
            verts.push_back(planePoint(desc.centerMeters, basis, rr * std::cos(a), rr * std::sin(a), zOff));
        }
        std::array<float, 4> fillCol = s.color;
        fillCol[3] *= 0.35f;
        parts.push_back(Vector::polygon(VectorPolygonDesc{
            .verticesMeters = std::move(verts),
            .centerMeters = desc.centerMeters,
            .normal = desc.normal,
            .filled = s.filled,
            .showOutline = true,
            .strokeWidthPx = s.strokeWidthPx,
            .fillColor = fillCol,
            .strokeColor = s.color,
            .style = desc.style,
        }));
    }
    return Vector::merge(parts);
}

} // namespace stucanvas::modeling
