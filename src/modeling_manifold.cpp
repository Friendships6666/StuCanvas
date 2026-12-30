#include "modeling_manifold.h"

#include <manifold/cross_section.h>
#include <manifold/manifold.h>
#include <manifold/polygon.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <new>
#include <stdexcept>
#include <vector>

namespace {

using manifold::CrossSection;
using manifold::Manifold;
using manifold::MeshGL64;
using manifold::OpType;
using manifold::Polygons;
using manifold::SimplePolygon;
using manifold::vec2;

void clear(ScMeshBuffer* mesh) noexcept {
    if (!mesh) return;
    delete[] mesh->positions_xyz;
    delete[] mesh->triangle_indices;
    *mesh = ScMeshBuffer{};
}

int exportMesh(const MeshGL64& source, ScMeshBuffer* out) {
    if (!out || source.numProp < 3 || source.triVerts.size() % 3 != 0) return 1;
    const auto vertexCount = source.NumVert();
    const auto triangleCount = source.triVerts.size() / 3;
    if (vertexCount > std::numeric_limits<std::uint64_t>::max() / 3 ||
        vertexCount > std::numeric_limits<std::uint32_t>::max()) return 2;

    ScMeshBuffer result{};
    result.vertex_count = static_cast<std::uint64_t>(vertexCount);
    result.triangle_count = static_cast<std::uint64_t>(triangleCount);
    result.positions_xyz = new (std::nothrow) double[static_cast<std::size_t>(vertexCount) * 3];
    if (vertexCount && !result.positions_xyz) return 3;
    result.triangle_indices = new (std::nothrow) std::uint32_t[triangleCount * 3];
    if (triangleCount && !result.triangle_indices) {
        delete[] result.positions_xyz;
        return 3;
    }

    for (std::size_t i = 0; i < vertexCount; ++i) {
        const auto p = source.GetVertPos(i);
        result.positions_xyz[i * 3 + 0] = p[0];
        result.positions_xyz[i * 3 + 1] = p[1];
        result.positions_xyz[i * 3 + 2] = p[2];
    }
    for (std::size_t i = 0; i < source.triVerts.size(); ++i) {
        if (source.triVerts[i] >= vertexCount || source.triVerts[i] > std::numeric_limits<std::uint32_t>::max()) {
            delete[] result.positions_xyz;
            delete[] result.triangle_indices;
            return 2;
        }
        result.triangle_indices[i] = static_cast<std::uint32_t>(source.triVerts[i]);
    }
    *out = result;
    return 0;
}

Manifold solidFrom(const double* positions, std::uint64_t vertexCount,
                  const std::uint32_t* indices, std::uint64_t triangleCount) {
    if ((vertexCount && !positions) || (triangleCount && !indices))
        throw std::invalid_argument("null mesh input");
    if (vertexCount > std::numeric_limits<std::uint64_t>::max() / 3 ||
        triangleCount > std::numeric_limits<std::uint64_t>::max() / 3)
        throw std::length_error("mesh input overflow");
    MeshGL64 mesh;
    mesh.numProp = 3;
    if (vertexCount != 0) {
        mesh.vertProperties.assign(positions, positions + static_cast<std::size_t>(vertexCount) * 3);
        for (const double coord : mesh.vertProperties) {
            if (!std::isfinite(coord)) throw std::invalid_argument("mesh coordinates must be finite");
        }
    }
    mesh.triVerts.reserve(static_cast<std::size_t>(triangleCount) * 3);
    for (std::size_t i = 0; i < static_cast<std::size_t>(triangleCount) * 3; ++i) {
        if (indices[i] >= vertexCount) throw std::out_of_range("mesh index out of range");
        mesh.triVerts.push_back(indices[i]);
    }
    Manifold solid(mesh);
    // Retry only a topological failure. MeshGL handles duplicate seam vertices
    // without welding already valid solids or accepting a failed repair.
    if (solid.Status()==Manifold::Error::NotManifold && mesh.Merge())
        return Manifold(mesh);
    return solid;
}

OpType operation(std::uint8_t value) {
    if (value == 0) return OpType::Add;
    if (value == 1) return OpType::Subtract;
    if (value == 2) return OpType::Intersect;
    throw std::invalid_argument("unknown Manifold boolean operation");
}

int exportManifold(const Manifold& manifold, ScMeshBuffer* out) {
    if (manifold.Status() != Manifold::Error::NoError) return 4;
    return exportMesh(manifold.GetMeshGL64(), out);
}

} // namespace

extern "C" int sc_manifold_fast_boolean_mesh3(
    const double* aPositions, std::uint64_t aVertexCount,
    const std::uint32_t* aIndices, std::uint64_t aTriangleCount,
    const double* bPositions, std::uint64_t bVertexCount,
    const std::uint32_t* bIndices, std::uint64_t bTriangleCount,
    std::uint8_t op, ScMeshBuffer* out) {
    if (!out) return 1;
    *out = ScMeshBuffer{};
    try {
        const Manifold a(solidFrom(aPositions, aVertexCount, aIndices, aTriangleCount));
        const Manifold b(solidFrom(bPositions, bVertexCount, bIndices, bTriangleCount));
        if (a.Status() != Manifold::Error::NoError || b.Status() != Manifold::Error::NoError) return 2;
        return exportManifold(a.Boolean(b, operation(op)), out);
    } catch (...) {
        clear(out);
        return 3;
    }
}

extern "C" int sc_manifold_primitive_cube(double x, double y, double z,
                                           std::uint8_t centered, ScMeshBuffer* out) {
    if (!out || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        x <= 0.0 || y <= 0.0 || z <= 0.0) return 1;
    *out = ScMeshBuffer{};
    try { return exportManifold(Manifold::Cube(manifold::vec3(x, y, z), centered != 0), out); }
    catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_primitive_sphere(double radius, std::int32_t segments,
                                             ScMeshBuffer* out) {
    if (!out || !std::isfinite(radius) || radius <= 0.0 || segments < 0) return 1;
    *out = ScMeshBuffer{};
    try { return exportManifold(Manifold::Sphere(radius, segments), out); }
    catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_primitive_cylinder(double height, double radiusLow, double radiusHigh,
                                               std::int32_t segments, std::uint8_t centered,
                                               ScMeshBuffer* out) {
    if (!out || !std::isfinite(height) || !std::isfinite(radiusLow) || !std::isfinite(radiusHigh) ||
        height <= 0.0 || radiusLow <= 0.0 || radiusHigh < 0.0 || segments < 0) return 1;
    *out = ScMeshBuffer{};
    try {
        return exportManifold(Manifold::Cylinder(height, radiusLow, radiusHigh, segments, centered != 0), out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_primitive_torus(double majorRadius, double minorRadius,
                                            std::int32_t segments, ScMeshBuffer* out) {
    if (!out || !std::isfinite(majorRadius) || !std::isfinite(minorRadius) ||
        majorRadius <= 0.0 || minorRadius <= 0.0 || !(majorRadius > minorRadius) || segments < 0) {
        return 1;
    }
    *out = ScMeshBuffer{};
    try {
        const auto section = CrossSection::Circle(minorRadius, segments).Translate(vec2(majorRadius, 0.0));
        return exportManifold(Manifold::Revolve(section.ToPolygons(), segments, 360.0), out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_primitive_screw(double length, double majorRadius, double minorRadius,
                                            double pitch, std::int32_t circularSegments,
                                            std::uint8_t centered, ScMeshBuffer* out) {
    if (!out || !std::isfinite(length) || !std::isfinite(majorRadius) ||
        !std::isfinite(minorRadius) || !std::isfinite(pitch) ||
        length <= 0.0 || majorRadius <= 0.0 || minorRadius <= 0.0 ||
        !(majorRadius > minorRadius) || pitch <= 0.0 || circularSegments < 0) {
        return 1;
    }
    *out = ScMeshBuffer{};
    try {
        const int segs = circularSegments > 0 ? std::max(12, circularSegments) : 32;
        const double twoPi = 2.0 * std::acos(-1.0);
        SimplePolygon poly;
        poly.reserve(static_cast<std::size_t>(segs));
        for (int i = 0; i < segs; ++i) {
            const double u = static_cast<double>(i) / static_cast<double>(segs);
            const double theta = u * twoPi;
            // ISO-style trapezoidal thread tooth profile around [0, 1)
            double r = minorRadius;
            if (u < 0.16) {
                r = majorRadius;
            } else if (u < 0.48) {
                const double t = (u - 0.16) / 0.32;
                r = majorRadius + (minorRadius - majorRadius) * t;
            } else if (u < 0.68) {
                r = minorRadius;
            } else {
                const double t = (u - 0.68) / 0.32;
                r = minorRadius + (majorRadius - minorRadius) * t;
            }
            poly.push_back(vec2(r * std::cos(theta), r * std::sin(theta)));
        }
        const double turns = length / pitch;
        const double twistDegrees = turns * 360.0;
        const int nDivisions = std::max(8, static_cast<int>(std::ceil(turns * 24.0)));
        Manifold screw = Manifold::Extrude(Polygons{std::move(poly)}, length, nDivisions, twistDegrees);
        if (centered) {
            screw = screw.Translate({0.0, 0.0, -0.5 * length});
        }
        return exportManifold(screw, out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_extrude_circle(double radius, double height,
                                           std::int32_t segments, ScMeshBuffer* out) {
    if (!out || !std::isfinite(radius) || !std::isfinite(height) ||
        radius <= 0.0 || height <= 0.0 || segments < 0) return 1;
    *out = ScMeshBuffer{};
    try {
        const auto section = CrossSection::Circle(radius, segments);
        return exportManifold(Manifold::Extrude(section.ToPolygons(), height), out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_extrude_square(double sizeX, double sizeY, double height,
                                           std::uint8_t centered, ScMeshBuffer* out) {
    if (!out || !std::isfinite(sizeX) || !std::isfinite(sizeY) || !std::isfinite(height) ||
        sizeX <= 0.0 || sizeY <= 0.0 || height <= 0.0) return 1;
    *out = ScMeshBuffer{};
    try {
        const auto section = CrossSection::Square(vec2(sizeX, sizeY), centered != 0);
        return exportManifold(Manifold::Extrude(section.ToPolygons(), height), out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_revolve_circle(double centerX, double centerY, double radius,
                                           std::int32_t segments, double degrees,
                                           ScMeshBuffer* out) {
    if (!out || !std::isfinite(centerX) || !std::isfinite(centerY) ||
        !std::isfinite(radius) || !std::isfinite(degrees) ||
        radius <= 0.0 || segments < 0 || degrees <= 0.0 || degrees > 360.0) return 1;
    *out = ScMeshBuffer{};
    try {
        const auto section = CrossSection::Circle(radius, segments).Translate(vec2(centerX, centerY));
        return exportManifold(Manifold::Revolve(section.ToPolygons(), segments, degrees), out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_revolve_polygon(const double* xy, std::uint64_t count,
                               std::int32_t segments, double degrees, ScMeshBuffer* out) {
    if (!out || !xy || count < 3 || segments < 3 || !(degrees > 0 && degrees <= 360)) return 1;
    *out = ScMeshBuffer{};
    try {
        manifold::SimplePolygon polygon;
        polygon.reserve(count);
        for (std::uint64_t i = 0; i < count; ++i) {
            const double x = xy[2 * i];
            const double y = xy[2 * i + 1];
            if (!std::isfinite(x) || !std::isfinite(y)) return 1;
            polygon.emplace_back(x, y);
        }
        const CrossSection section({polygon});
        return exportManifold(Manifold::Revolve(section.ToPolygons(), segments, degrees), out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_revolve_rectangle(double minX, double minY, double maxX, double maxY,
                                               std::int32_t segments, double degrees,
                                               ScMeshBuffer* out) {
    if (!out || !std::isfinite(minX) || !std::isfinite(minY) ||
        !std::isfinite(maxX) || !std::isfinite(maxY) || !std::isfinite(degrees) ||
        maxX <= minX || maxY <= minY || segments < 0 || degrees <= 0.0 || degrees > 360.0) {
        return 1;
    }
    *out = ScMeshBuffer{};
    try {
        const double sx = maxX - minX;
        const double sy = maxY - minY;
        const auto section = CrossSection::Square(vec2(sx, sy), false).Translate(vec2(minX, minY));
        return exportManifold(Manifold::Revolve(section.ToPolygons(), segments, degrees), out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_transform_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double tx, double ty, double tz,
    double rxDeg, double ryDeg, double rzDeg,
    double sx, double sy, double sz,
    ScMeshBuffer* out) {
    if (!out || !std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(tz) ||
        !std::isfinite(rxDeg) || !std::isfinite(ryDeg) || !std::isfinite(rzDeg) ||
        !std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz) ||
        sx <= 0.0 || sy <= 0.0 || sz <= 0.0 ||
        (vertexCount > 0 && !positions) || (triangleCount > 0 && !indices)) {
        return 1;
    }
    *out = ScMeshBuffer{};
    try {
        constexpr double kPi = 3.14159265358979323846;
        const double rx = rxDeg * (kPi / 180.0);
        const double ry = ryDeg * (kPi / 180.0);
        const double rz = rzDeg * (kPi / 180.0);
        const double cx = std::cos(rx), sxr = std::sin(rx);
        const double cy = std::cos(ry), syr = std::sin(ry);
        const double cz = std::cos(rz), szr = std::sin(rz);

        auto posBuf = vertexCount ? std::make_unique<double[]>(static_cast<std::size_t>(vertexCount) * 3) : nullptr;
        auto idxBuf = triangleCount ? std::make_unique<std::uint32_t[]>(static_cast<std::size_t>(triangleCount) * 3) : nullptr;

        for (std::uint64_t i = 0; i < vertexCount; ++i) {
            const double px = positions[i * 3 + 0];
            const double py = positions[i * 3 + 1];
            const double pz = positions[i * 3 + 2];
            if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
                return 2;
            }
            const double x0 = px * sx;
            const double y0 = py * sy;
            const double z0 = pz * sz;
            // Rx
            const double x1 = x0;
            const double y1 = y0 * cx - z0 * sxr;
            const double z1 = y0 * sxr + z0 * cx;
            // Ry
            const double x2 = x1 * cy + z1 * syr;
            const double y2 = y1;
            const double z2 = -x1 * syr + z1 * cy;
            // Rz + Translate
            posBuf[i * 3 + 0] = x2 * cz - y2 * szr + tx;
            posBuf[i * 3 + 1] = x2 * szr + y2 * cz + ty;
            posBuf[i * 3 + 2] = z2 + tz;
        }
        for (std::uint64_t i = 0; i < triangleCount * 3; ++i) {
            if (indices[i] >= vertexCount) {
                return 2;
            }
            idxBuf[i] = indices[i];
        }
        out->vertex_count = vertexCount;
        out->triangle_count = triangleCount;
        out->positions_xyz = posBuf.release();
        out->triangle_indices = idxBuf.release();
        return 0;
    } catch (...) { clear(out); return 3; }
}

extern "C" int sc_manifold_mirror_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double nx, double ny, double nz, ScMeshBuffer* out) {
    if (!out || !std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz) ||
        (nx == 0.0 && ny == 0.0 && nz == 0.0) ||
        (vertexCount > 0 && !positions) || (triangleCount > 0 && !indices)) {
        return 1;
    }
    *out = ScMeshBuffer{};
    try {
        const double len = std::hypot(nx, ny, nz);
        if (!(len > 0.0) || !std::isfinite(len)) return 1;
        const double ux = nx / len;
        const double uy = ny / len;
        const double uz = nz / len;

        auto posBuf = vertexCount ? std::make_unique<double[]>(static_cast<std::size_t>(vertexCount) * 3) : nullptr;
        auto idxBuf = triangleCount ? std::make_unique<std::uint32_t[]>(static_cast<std::size_t>(triangleCount) * 3) : nullptr;

        for (std::uint64_t i = 0; i < vertexCount; ++i) {
            const double px = positions[i * 3 + 0];
            const double py = positions[i * 3 + 1];
            const double pz = positions[i * 3 + 2];
            if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
                return 2;
            }
            const double dot = px * ux + py * uy + pz * uz;
            posBuf[i * 3 + 0] = px - 2.0 * dot * ux;
            posBuf[i * 3 + 1] = py - 2.0 * dot * uy;
            posBuf[i * 3 + 2] = pz - 2.0 * dot * uz;
        }
        for (std::uint64_t t = 0; t < triangleCount; ++t) {
            const std::uint32_t i0 = indices[t * 3 + 0];
            const std::uint32_t i1 = indices[t * 3 + 1];
            const std::uint32_t i2 = indices[t * 3 + 2];
            if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) {
                return 2;
            }
            idxBuf[t * 3 + 0] = i0;
            idxBuf[t * 3 + 1] = i2;
            idxBuf[t * 3 + 2] = i1;
        }
        out->vertex_count = vertexCount;
        out->triangle_count = triangleCount;
        out->positions_xyz = posBuf.release();
        out->triangle_indices = idxBuf.release();
        return 0;
    } catch (...) { clear(out); return 3; }
}

extern "C" int sc_manifold_trim_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double nx, double ny, double nz, double originOffset, ScMeshBuffer* out) {
    if (!out || !std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz) ||
        !std::isfinite(originOffset) || (nx == 0.0 && ny == 0.0 && nz == 0.0)) {
        return 1;
    }
    *out = ScMeshBuffer{};
    try {
        const Manifold m(solidFrom(positions, vertexCount, indices, triangleCount));
        if (m.Status() != Manifold::Error::NoError) return 2;
        return exportManifold(m.TrimByPlane(manifold::vec3(nx, ny, nz), originOffset), out);
    } catch (...) { clear(out); return 3; }
}

extern "C" int sc_manifold_hull_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    ScMeshBuffer* out) {
    if (!out || !positions || vertexCount < 4) return 1;
    *out = ScMeshBuffer{};
    try {
        if (!indices || triangleCount == 0) {
            std::vector<manifold::vec3> pts;
            pts.reserve(static_cast<std::size_t>(vertexCount));
            for (std::uint64_t i = 0; i < vertexCount; ++i) {
                const double x = positions[i * 3 + 0];
                const double y = positions[i * 3 + 1];
                const double z = positions[i * 3 + 2];
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return 1;
                pts.emplace_back(x, y, z);
            }
            return exportManifold(Manifold::Hull(pts), out);
        }
        const Manifold m(solidFrom(positions, vertexCount, indices, triangleCount));
        if (m.Status() != Manifold::Error::NoError) return 2;
        return exportManifold(m.Hull(), out);
    } catch (...) { clear(out); return 3; }
}

extern "C" int sc_manifold_refine_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double maxEdgeLength, ScMeshBuffer* out) {
    if (!out || !std::isfinite(maxEdgeLength) || maxEdgeLength <= 0.0) return 1;
    *out = ScMeshBuffer{};
    try {
        const Manifold m(solidFrom(positions, vertexCount, indices, triangleCount));
        if (m.Status() != Manifold::Error::NoError) return 2;
        return exportManifold(m.RefineToLength(maxEdgeLength), out);
    } catch (...) { clear(out); return 3; }
}

extern "C" int sc_manifold_smooth_refine_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double minSharpAngleDeg, double minSmoothness, std::int32_t subdivisions,
    ScMeshBuffer* out) {
    if (!out || !std::isfinite(minSharpAngleDeg) || !std::isfinite(minSmoothness) ||
        minSharpAngleDeg < 0.0 || minSharpAngleDeg > 180.0 ||
        minSmoothness < 0.0 || minSmoothness > 1.0 || subdivisions < 1) {
        return 1;
    }
    *out = ScMeshBuffer{};
    try {
        const Manifold m(solidFrom(positions, vertexCount, indices, triangleCount));
        if (m.Status() != Manifold::Error::NoError) return 2;
        if (subdivisions == 1) return exportManifold(m, out);
        return exportManifold(m.SmoothOut(minSharpAngleDeg, minSmoothness).Refine(subdivisions), out);
    } catch (...) { clear(out); return 3; }
}

extern "C" int sc_manifold_extrude_polygon2(
    const double* xyPoints, std::uint64_t pointCount,
    double height, std::uint8_t centered, ScMeshBuffer* out) {
    if (!out || !xyPoints || pointCount < 3 || !std::isfinite(height) || height <= 0.0) return 1;
    *out = ScMeshBuffer{};
    try {
        manifold::SimplePolygon poly;
        poly.reserve(static_cast<std::size_t>(pointCount));
        for (std::uint64_t i = 0; i < pointCount; ++i) {
            const double x = xyPoints[i * 2U + 0];
            const double y = xyPoints[i * 2U + 1];
            if (!std::isfinite(x) || !std::isfinite(y)) return 1;
            poly.emplace_back(x, y);
        }
        const CrossSection cs(poly,CrossSection::FillRule::NonZero);
        Manifold m = Manifold::Extrude(cs.ToPolygons(), height);
        if (centered != 0) m = m.Translate(manifold::vec3(0.0, 0.0, -0.5 * height));
        return exportManifold(m, out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_morph_polygon2_extrude(
    const double* aXy, std::uint64_t aCount,
    const double* bXy, std::uint64_t bCount,
    double t, double height, std::uint32_t resampleCount,
    std::uint8_t centered, ScMeshBuffer* out) {
    if (!out || !aXy || !bXy || aCount < 3 || bCount < 3 ||
        !std::isfinite(t) || !std::isfinite(height) || height <= 0.0) {
        return 1;
    }
    *out = ScMeshBuffer{};
    const double alpha = std::clamp(t, 0.0, 1.0);
    const std::size_t N = std::clamp<std::size_t>(resampleCount, 16U, 1024U);

    auto normalizeAndResample = [&](const double* ptr, std::uint64_t cnt) {
        std::vector<vec2> pts(static_cast<std::size_t>(cnt));
        for (std::uint64_t i = 0; i < cnt; ++i) {
            pts[i] = vec2(ptr[i * 2U + 0], ptr[i * 2U + 1]);
        }
        // Ensure CCW winding via signed shoelace area
        double area2 = 0.0;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const vec2& p0 = pts[i];
            const vec2& p1 = pts[(i + 1) % pts.size()];
            area2 += p0.x * p1.y - p1.x * p0.y;
        }
        if (area2 < 0.0) std::reverse(pts.begin(), pts.end());

        std::vector<double> cum(pts.size() + 1, 0.0);
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const vec2 d = pts[(i + 1) % pts.size()] - pts[i];
            cum[i + 1] = cum[i] + std::hypot(d.x, d.y);
        }
        const double perim = cum.back();
        std::vector<vec2> res(N);
        if (perim <= 1e-12) {
            std::fill(res.begin(), res.end(), pts[0]);
            return res;
        }
        std::size_t seg = 0;
        for (std::size_t k = 0; k < N; ++k) {
            const double target = (static_cast<double>(k) / static_cast<double>(N)) * perim;
            while (seg + 1 < pts.size() && cum[seg + 1] < target) ++seg;
            const double segLen = std::max(1e-12, cum[seg + 1] - cum[seg]);
            const double f = std::clamp((target - cum[seg]) / segLen, 0.0, 1.0);
            const vec2& p0 = pts[seg];
            const vec2& p1 = pts[(seg + 1) % pts.size()];
            res[k] = vec2(p0.x + f * (p1.x - p0.x), p0.y + f * (p1.y - p0.y));
        }
        return res;
    };

    try {
        const std::vector<vec2> rA = normalizeAndResample(aXy, aCount);
        const std::vector<vec2> rB = normalizeAndResample(bXy, bCount);

        // Optimal cyclic alignment minimizing sum of squared chord distances
        std::size_t bestShift = 0;
        double bestErr = std::numeric_limits<double>::infinity();
        for (std::size_t shift = 0; shift < N; ++shift) {
            double err = 0.0;
            for (std::size_t i = 0; i < N; ++i) {
                const vec2 d = rA[i] - rB[(i + shift) % N];
                err += d.x * d.x + d.y * d.y;
            }
            if (err < bestErr) {
                bestErr = err;
                bestShift = shift;
            }
        }

        manifold::SimplePolygon blended;
        blended.reserve(N);
        for (std::size_t i = 0; i < N; ++i) {
            const vec2& pa = rA[i];
            const vec2& pb = rB[(i + bestShift) % N];
            blended.emplace_back((1.0 - alpha) * pa.x + alpha * pb.x,
                                 (1.0 - alpha) * pa.y + alpha * pb.y);
        }
        const CrossSection cs({blended});
        Manifold m = Manifold::Extrude(cs.ToPolygons(), height);
        if (centered != 0) m = m.Translate(manifold::vec3(0.0, 0.0, -0.5 * height));
        return exportManifold(m, out);
    } catch (...) { clear(out); return 2; }
}

extern "C" int sc_manifold_implicit_contour_2d(
    double (*eval_fn)(double x, double y, void* user), void* user,
    double x_min, double x_max, double y_min, double y_max,
    double edge_length, double iso_level, ScPointListBuffer* out_segments_xyxy) {
    if (!eval_fn || !out_segments_xyxy) return 1;
    *out_segments_xyxy = ScPointListBuffer{};
    if (!(edge_length > 0.0) || x_max <= x_min || y_max <= y_min) return 1;
    try {
        const double halfZ = edge_length;
        const manifold::Box bounds(
            manifold::vec3(x_min, y_min, -halfZ),
            manifold::vec3(x_max, y_max, halfZ));
        const Manifold m = Manifold::LevelSet(
            [&](manifold::vec3 p) -> double {
                const double v = eval_fn(p.x, p.y, user) - iso_level;
                return std::isfinite(v) ? -v : -1.0;
            },
            bounds, edge_length, 0.0, -1.0, true);
        if (m.Status() != Manifold::Error::NoError || m.NumTri() == 0) return 0;

        const Polygons polys = m.Slice(0.0);
        const double eps = std::max(1e-6, edge_length * 1e-4);
        auto onBoxBorder = [&](const vec2& a, const vec2& b) {
            return (std::abs(a.x - x_min) <= eps && std::abs(b.x - x_min) <= eps) ||
                   (std::abs(a.x - x_max) <= eps && std::abs(b.x - x_max) <= eps) ||
                   (std::abs(a.y - y_min) <= eps && std::abs(b.y - y_min) <= eps) ||
                   (std::abs(a.y - y_max) <= eps && std::abs(b.y - y_max) <= eps);
        };

        std::vector<double> segs;
        for (const auto& ring : polys) {
            if (ring.size() < 2) continue;
            for (std::size_t i = 0; i < ring.size(); ++i) {
                const vec2& a = ring[i];
                const vec2& b = ring[(i + 1) % ring.size()];
                if (onBoxBorder(a, b)) continue;
                segs.push_back(a.x);
                segs.push_back(a.y);
                segs.push_back(b.x);
                segs.push_back(b.y);
            }
        }
        if (segs.empty()) return 0;
        double* buf = new (std::nothrow) double[segs.size()];
        if (!buf) return 3;
        std::copy(segs.begin(), segs.end(), buf);
        out_segments_xyxy->coords = buf;
        out_segments_xyxy->count = static_cast<std::uint64_t>(segs.size() / 4);
        return 0;
    } catch (...) {
        delete[] out_segments_xyxy->coords;
        *out_segments_xyxy = ScPointListBuffer{};
        return 2;
    }
}

extern "C" int sc_manifold_implicit_surface_mesh3(
    double (*eval_fn)(double x, double y, double z, void* user), void* user,
    double x_min, double x_max, double y_min, double y_max, double z_min, double z_max,
    double edge_length, double iso_level, double tolerance, ScMeshBuffer* out_mesh) {
    if (!eval_fn || !out_mesh) return 1;
    clear(out_mesh);
    if (!(edge_length > 0.0) || x_max <= x_min || y_max <= y_min || z_max <= z_min) return 1;
    try {
        const manifold::Box bounds(
            manifold::vec3(x_min, y_min, z_min),
            manifold::vec3(x_max, y_max, z_max));
        const Manifold m = Manifold::LevelSet(
            [&](manifold::vec3 p) -> double {
                const double v = eval_fn(p.x, p.y, p.z, user) - iso_level;
                return std::isfinite(v) ? -v : -1.0;
            },
            bounds, edge_length, 0.0, tolerance, true);
        return exportManifold(m, out_mesh);
    } catch (...) {
        clear(out_mesh);
        return 2;
    }
}

extern "C" int sc_manifold_triangulate_polygons2(
    const double* xy_points, const std::uint32_t* ring_counts, std::uint32_t ring_count,
    ScMeshBuffer* out_mesh) {
    if (!xy_points || !ring_counts || ring_count == 0 || !out_mesh) return 1;
    clear(out_mesh);
    try {
        Polygons polys;
        polys.reserve(ring_count);
        std::size_t cursor = 0;
        for (std::uint32_t r = 0; r < ring_count; ++r) {
            const std::uint32_t count = ring_counts[r];
            SimplePolygon ring;
            ring.reserve(count);
            for (std::uint32_t i = 0; i < count; ++i) {
                ring.emplace_back(xy_points[(cursor + i) * 2U + 0U],
                                  xy_points[(cursor + i) * 2U + 1U]);
            }
            cursor += count;
            if (ring.size() >= 3) polys.push_back(std::move(ring));
        }
        if (polys.empty()) return 0;
        const CrossSection cs(polys, CrossSection::FillRule::EvenOdd);
        const Polygons normalized = cs.ToPolygons();
        if (normalized.empty()) return 0;
        std::vector<vec2> flatPts;
        for (const auto& ring : normalized) {
            for (const auto& p : ring) flatPts.push_back(p);
        }
        const auto tris = manifold::Triangulate(normalized);
        if (flatPts.empty() || tris.empty()) return 0;

        out_mesh->vertex_count = flatPts.size();
        out_mesh->triangle_count = tris.size();
        out_mesh->positions_xyz = new double[flatPts.size() * 3U];
        out_mesh->triangle_indices = new std::uint32_t[tris.size() * 3U];
        for (std::size_t i = 0; i < flatPts.size(); ++i) {
            out_mesh->positions_xyz[i * 3U + 0U] = flatPts[i].x;
            out_mesh->positions_xyz[i * 3U + 1U] = flatPts[i].y;
            out_mesh->positions_xyz[i * 3U + 2U] = 0.0;
        }
        for (std::size_t i = 0; i < tris.size(); ++i) {
            out_mesh->triangle_indices[i * 3U + 0U] = static_cast<std::uint32_t>(tris[i].x);
            out_mesh->triangle_indices[i * 3U + 1U] = static_cast<std::uint32_t>(tris[i].y);
            out_mesh->triangle_indices[i * 3U + 2U] = static_cast<std::uint32_t>(tris[i].z);
        }
        return 0;
    } catch (...) {
        clear(out_mesh);
        return 2;
    }
}

extern "C" int sc_manifold_extrude_polygons2(
    const double* xy_points, const std::uint32_t* ring_counts, std::uint32_t ring_count,
    double height, std::uint32_t divisions, std::uint8_t centered, ScMeshBuffer* out_mesh) {
    if (!xy_points || !ring_counts || ring_count == 0 || !out_mesh || !(height > 0.0)) return 1;
    clear(out_mesh);
    try {
        Polygons polys;
        polys.reserve(ring_count);
        std::size_t cursor = 0;
        for (std::uint32_t r = 0; r < ring_count; ++r) {
            const std::uint32_t count = ring_counts[r];
            SimplePolygon ring;
            ring.reserve(count);
            for (std::uint32_t i = 0; i < count; ++i) {
                ring.emplace_back(xy_points[(cursor + i) * 2U + 0U],
                                  xy_points[(cursor + i) * 2U + 1U]);
            }
            cursor += count;
            if (ring.size() >= 3) polys.push_back(std::move(ring));
        }
        if (polys.empty()) return 1;
        const CrossSection cs(polys, CrossSection::FillRule::EvenOdd);
        const Polygons normalized = cs.ToPolygons();
        if (normalized.empty()) return 1;
        Manifold m = Manifold::Extrude(normalized, height, static_cast<int>(std::max<std::uint32_t>(1U, divisions)));
        if (centered != 0) m = m.Translate(manifold::vec3(0.0, 0.0, -0.5 * height));
        return exportManifold(m, out_mesh);
    } catch (...) {
        clear(out_mesh);
        return 2;
    }
}

namespace {
CrossSection buildUnionCrossSectionFromSvgXPaths(
    const double* xy_points,
    const std::uint32_t* ring_counts,
    const std::uint32_t* path_ring_counts,
    const std::uint8_t* path_fill_rules,
    std::uint32_t path_count) {
    // Apply each path's fill rule before union. Repeated binary union rebuilds
    // every previous contour for each additional path.
    std::vector<CrossSection> sections;
    sections.reserve(path_count);
    std::size_t ptCursor = 0;
    std::size_t ringCursor = 0;
    for (std::uint32_t p = 0; p < path_count; ++p) {
        const std::uint32_t rCount = path_ring_counts[p];
        Polygons elemPolys;
        elemPolys.reserve(rCount);
        for (std::uint32_t r = 0; r < rCount; ++r) {
            const std::uint32_t count = ring_counts[ringCursor++];
            SimplePolygon ring;
            ring.reserve(count);
            for (std::uint32_t i = 0; i < count; ++i) {
                ring.emplace_back(xy_points[(ptCursor + i) * 2U + 0U],
                                  xy_points[(ptCursor + i) * 2U + 1U]);
            }
            ptCursor += count;
            if (ring.size() >= 3U) elemPolys.push_back(std::move(ring));
        }
        if (elemPolys.empty()) continue;
        const auto rule = (path_fill_rules != nullptr && path_fill_rules[p] != 0U)
                              ? CrossSection::FillRule::EvenOdd
                              : CrossSection::FillRule::NonZero;
        sections.emplace_back(elemPolys,rule);
    }
    if (sections.empty()) return {};
    if (sections.size()==1) return std::move(sections.front());
    return CrossSection::BatchBoolean(sections,OpType::Add);
}
} // namespace

extern "C" int sc_manifold_triangulate_svgx_paths2(
    const double* xy_points,
    const std::uint32_t* ring_counts,
    const std::uint32_t* path_ring_counts,
    const std::uint8_t* path_fill_rules,
    std::uint32_t path_count,
    ScMeshBuffer* out_mesh) {
    if (!xy_points || !ring_counts || !path_ring_counts || path_count == 0 || !out_mesh) return 1;
    clear(out_mesh);
    try {
        const CrossSection cs = buildUnionCrossSectionFromSvgXPaths(
            xy_points, ring_counts, path_ring_counts, path_fill_rules, path_count);
        const Polygons normalized = cs.ToPolygons();
        if (normalized.empty()) return 0;
        std::vector<vec2> flatPts;
        for (const auto& ring : normalized) {
            for (const auto& p : ring) flatPts.push_back(p);
        }
        const auto tris = manifold::Triangulate(normalized);
        if (flatPts.empty() || tris.empty()) return 0;
        out_mesh->vertex_count = flatPts.size();
        out_mesh->triangle_count = tris.size();
        out_mesh->positions_xyz = new double[flatPts.size() * 3U];
        out_mesh->triangle_indices = new std::uint32_t[tris.size() * 3U];
        for (std::size_t i = 0; i < flatPts.size(); ++i) {
            out_mesh->positions_xyz[i * 3U + 0U] = flatPts[i].x;
            out_mesh->positions_xyz[i * 3U + 1U] = flatPts[i].y;
            out_mesh->positions_xyz[i * 3U + 2U] = 0.0;
        }
        for (std::size_t i = 0; i < tris.size(); ++i) {
            out_mesh->triangle_indices[i * 3U + 0U] = static_cast<std::uint32_t>(tris[i].x);
            out_mesh->triangle_indices[i * 3U + 1U] = static_cast<std::uint32_t>(tris[i].y);
            out_mesh->triangle_indices[i * 3U + 2U] = static_cast<std::uint32_t>(tris[i].z);
        }
        return 0;
    } catch (...) {
        clear(out_mesh);
        return 2;
    }
}

extern "C" int sc_manifold_extrude_svgx_paths2(
    const double* xy_points,
    const std::uint32_t* ring_counts,
    const std::uint32_t* path_ring_counts,
    const std::uint8_t* path_fill_rules,
    std::uint32_t path_count,
    double height, std::uint32_t divisions, std::uint8_t centered, ScMeshBuffer* out_mesh) {
    if (!xy_points || !ring_counts || !path_ring_counts || path_count == 0 || !out_mesh || !(height > 0.0)) return 1;
    clear(out_mesh);
    try {
        const CrossSection cs = buildUnionCrossSectionFromSvgXPaths(
            xy_points, ring_counts, path_ring_counts, path_fill_rules, path_count);
        const Polygons normalized = cs.ToPolygons();
        if (normalized.empty()) return 0;
        Manifold m = Manifold::Extrude(normalized, height, static_cast<int>(std::max<std::uint32_t>(1U, divisions)));
        if (centered != 0) m = m.Translate(manifold::vec3(0.0, 0.0, -0.5 * height));
        return exportManifold(m, out_mesh);
    } catch (...) {
        clear(out_mesh);
        return 2;
    }
}

extern "C" void sc_manifold_ops_release_mesh(ScMeshBuffer* mesh) { clear(mesh); }

extern "C" void sc_manifold_ops_release_points(ScPointListBuffer* buf) {
    if (!buf) return;
    delete[] buf->coords;
    *buf = ScPointListBuffer{};
}
