#pragma once

namespace stucanvas::modeling {

namespace detail {
struct OcctShapeHolder {
    std::uint32_t id{0};
    inline ~OcctShapeHolder() {
        if (id != 0) {
            sc_occt_release_shape(id);
        }
    }
};
} // namespace detail

namespace modeling_detail {


inline constexpr double kPi = std::numbers::pi_v<double>;
inline constexpr double kDegToRad = kPi / 180.0;

[[noreturn]] inline void throwBackendError(const char* op) {
    const char* err = sc_geometry_last_error();
    throw std::runtime_error(std::string(op) + ": " + (err && *err ? err : "backend error"));
}

inline void checkStatus(int rc, const char* op) {
    if (rc != 0) {
        throwBackendError(op);
    }
}

struct ScMeshGuard {
    ScMeshBuffer buf{};
    void (*releaser)(ScMeshBuffer*){nullptr};
    inline ~ScMeshGuard() {
        if (releaser) {
            releaser(&buf);
        }
    }
};

struct ScOcctMeshGuard {
    ScOcctMeshBuffer buf{};
    inline ~ScOcctMeshGuard() {
        sc_occt_release_mesh(&buf);
    }
};

struct ScPointListGuard {
    ScPointListBuffer buf{};
    void (*releaser)(ScPointListBuffer*){nullptr};
    inline ~ScPointListGuard() {
        if (releaser) {
            releaser(&buf);
        }
    }
};

inline void assignFromBuffer(const ScMeshBuffer& buf, std::vector<double>& positions, std::vector<std::uint32_t>& indices) {
    positions.assign(buf.positions_xyz, buf.positions_xyz + buf.vertex_count * 3U);
    indices.assign(buf.triangle_indices, buf.triangle_indices + buf.triangle_count * 3U);
}

inline void assignFromOcctBuffer(const ScOcctMeshBuffer& buf, std::vector<double>& positions, std::vector<std::uint32_t>& indices) {
    positions.assign(buf.positions_xyz, buf.positions_xyz + buf.vertex_count * 3U);
    indices.assign(buf.triangle_indices, buf.triangle_indices + buf.triangle_count * 3U);
}

inline Mat4d makeTranslationMat(Point3d d) noexcept {
    Mat4d matRowMajor = Mat4d::identity();
    matRowMajor.rows[3] = d.x;
    matRowMajor.rows[7] = d.y;
    matRowMajor.rows[11] = d.z;
    return matRowMajor;
}

inline Mat4d makeScaleMat(Point3d s) noexcept {
    Mat4d matRowMajor = Mat4d::identity();
    matRowMajor.rows[0] = s.x;
    matRowMajor.rows[5] = s.y;
    matRowMajor.rows[10] = s.z;
    return matRowMajor;
}

inline Mat4d makeEulerDegMat(Point3d eulerDeg) noexcept {
    const double rx = eulerDeg.x * kDegToRad;
    const double ry = eulerDeg.y * kDegToRad;
    const double rz = eulerDeg.z * kDegToRad;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);

    // Rz * Ry * Rx
    Mat4d rotRowMajor = Mat4d::identity();
    rotRowMajor.rows[0] = cz * cy;
    rotRowMajor.rows[1] = cz * sy * sx - sz * cx;
    rotRowMajor.rows[2] = cz * sy * cx + sz * sx;
    rotRowMajor.rows[4] = sz * cy;
    rotRowMajor.rows[5] = sz * sy * sx + cz * cx;
    rotRowMajor.rows[6] = sz * sy * cx - cz * sx;
    rotRowMajor.rows[8] = -sy;
    rotRowMajor.rows[9] = cy * sx;
    rotRowMajor.rows[10] = cy * cx;
    return rotRowMajor;
}

inline std::shared_ptr<const detail::OcctShapeHolder> wrapOcctShape(std::uint32_t id) {
    if (id == 0) {
        throw std::runtime_error("OCCT returned null shape id");
    }
    auto holder = std::make_shared<detail::OcctShapeHolder>();
    holder->id = id;
    return holder;
}

inline std::vector<Point3d> computeVertexNormals(const std::vector<double>& pos, const std::vector<std::uint32_t>& idx) {
    const std::size_t vCount = pos.size() / 3U;
    std::vector<Point3d> normals(vCount, {0.0, 0.0, 0.0});
    for (std::size_t i = 0; i + 2 < idx.size(); i += 3) {
        const std::uint32_t i0 = idx[i];
        const std::uint32_t i1 = idx[i + 1];
        const std::uint32_t i2 = idx[i + 2];
        if (i0 >= vCount || i1 >= vCount || i2 >= vCount) continue;
        const Point3d p0{pos[i0 * 3], pos[i0 * 3 + 1], pos[i0 * 3 + 2]};
        const Point3d p1{pos[i1 * 3], pos[i1 * 3 + 1], pos[i1 * 3 + 2]};
        const Point3d p2{pos[i2 * 3], pos[i2 * 3 + 1], pos[i2 * 3 + 2]};
        const Point3d e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
        const Point3d e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
        const Point3d fn{
            e1.y * e2.z - e1.z * e2.y,
            e1.z * e2.x - e1.x * e2.z,
            e1.x * e2.y - e1.y * e2.x
        };
        for (const std::uint32_t vi : {i0, i1, i2}) {
            normals[vi].x += fn.x;
            normals[vi].y += fn.y;
            normals[vi].z += fn.z;
        }
    }
    for (auto& n : normals) {
        const double l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        if (l > 1e-15) {
            n.x /= l;
            n.y /= l;
            n.z /= l;
        } else {
            n = {0.0, 1.0, 0.0};
        }
    }
    return normals;
}

inline std::vector<double> computeVertexWeights(const MeshVertexSelector& sel,
                                         const std::vector<double>& pos,
                                         const std::vector<std::uint32_t>& idx) {
    const std::size_t vCount = pos.size() / 3U;
    if (!sel) {
        return std::vector<double>(vCount, 1.0);
    }
    const auto normals = computeVertexNormals(pos, idx);
    std::vector<double> weights(vCount, 0.0);
    for (std::size_t i = 0; i < vCount; ++i) {
        const MeshVertexSample sample{
            .index = static_cast<std::uint32_t>(i),
            .position = {pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]},
            .normal = normals[i],
        };
        weights[i] = sel.eval(sample);
    }
    return weights;
}

inline std::vector<std::uint8_t> computeFaceMask(const MeshFaceSelector& sel,
                                          const std::vector<double>& pos,
                                          const std::vector<std::uint32_t>& idx) {
    if (!sel) return {};
    const std::size_t fCount = idx.size() / 3U;
    const std::size_t vCount = pos.size() / 3U;
    std::vector<std::uint8_t> mask(fCount, 0);
    for (std::size_t f = 0; f < fCount; ++f) {
        const std::uint32_t i0 = idx[f * 3], i1 = idx[f * 3 + 1], i2 = idx[f * 3 + 2];
        if (i0 >= vCount || i1 >= vCount || i2 >= vCount) continue;
        const Point3d p0{pos[i0 * 3], pos[i0 * 3 + 1], pos[i0 * 3 + 2]};
        const Point3d p1{pos[i1 * 3], pos[i1 * 3 + 1], pos[i1 * 3 + 2]};
        const Point3d p2{pos[i2 * 3], pos[i2 * 3 + 1], pos[i2 * 3 + 2]};
        const Point3d e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
        const Point3d e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
        Point3d fn{
            e1.y * e2.z - e1.z * e2.y,
            e1.z * e2.x - e1.x * e2.z,
            e1.x * e2.y - e1.y * e2.x
        };
        const double dblArea = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
        if (dblArea > 1e-15) {
            fn.x /= dblArea;
            fn.y /= dblArea;
            fn.z /= dblArea;
        }
        const MeshFaceSample sample{
            .index = static_cast<std::uint32_t>(f),
            .center = {(p0.x + p1.x + p2.x) / 3.0, (p0.y + p1.y + p2.y) / 3.0, (p0.z + p1.z + p2.z) / 3.0},
            .normal = fn,
            .area = 0.5 * dblArea,
        };
        if (sel.test(sample)) mask[f] = 1;
    }
    return mask;
}

inline bool occtEdgePredicateTrampoline(std::uint32_t index,
                                 double x0, double y0, double z0,
                                 double xm, double ym, double zm,
                                 double x1, double y1, double z1,
                                 double length, void* userData) {
    const auto* sel = static_cast<const BrepEdgeSelector*>(userData);
    return sel->test(BrepEdgeSample{
        .index = index,
        .start = {x0, y0, z0},
        .midpoint = {xm, ym, zm},
        .end = {x1, y1, z1},
        .length = length,
    });
}

inline bool occtFacePredicateTrampoline(std::uint32_t index,
                                 double cx, double cy, double cz,
                                 double nx, double ny, double nz,
                                 double area, void* userData) {
    const auto* sel = static_cast<const BrepFaceSelector*>(userData);
    return sel->test(BrepFaceSample{
        .index = index,
        .center = {cx, cy, cz},
        .normal = {nx, ny, nz},
        .area = area,
    });
}

inline detail::VdbDenseVolume toVdbDense(const Volume3d& v) {
    detail::VdbDenseVolume out;
    out.width = v.width();
    out.height = v.height();
    out.depth = v.depth();
    out.boundsMin[0] = v.boundsMin().x;
    out.boundsMin[1] = v.boundsMin().y;
    out.boundsMin[2] = v.boundsMin().z;
    out.boundsMax[0] = v.boundsMax().x;
    out.boundsMax[1] = v.boundsMax().y;
    out.boundsMax[2] = v.boundsMax().z;
    out.voxelSize = v.voxelSize();
    out.kind = v.fieldKind() == VolumeFieldKind::LevelSet
                   ? detail::VdbFieldKind::LevelSet
                   : detail::VdbFieldKind::Fog;
    out.density = v.density();
    out.temperature = v.temperature();
    out.flame = v.flame();
    return out;
}

inline Volume3d fromVdbDense(detail::VdbDenseVolume in, ArtBinding art = {}) {
    auto kind = in.kind == detail::VdbFieldKind::LevelSet
                    ? VolumeFieldKind::LevelSet
                    : VolumeFieldKind::Fog;
    auto v = Volume3d::grid(
        in.width, in.height, in.depth,
        {in.boundsMin[0], in.boundsMin[1], in.boundsMin[2]},
        {in.boundsMax[0], in.boundsMax[1], in.boundsMax[2]},
        kind,
        std::move(in.density),
        std::move(in.temperature),
        std::move(in.flame));
    if (art.materialId != 0) {
        v = std::move(v).withMaterial(art.materialId);
    }
    if (art.customShaderArtId != 0) {
        v = std::move(v).withCustomShader(art.customShaderArtId);
    }
    return v;
}


} // namespace modeling_detail

} // namespace stucanvas::modeling
