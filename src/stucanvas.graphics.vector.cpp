module;

#include "graphics_vma.h"
#include "utils/pinned_vector.hpp"
#include "graphics_stb.h"
#include "graphics_ffmpeg.h"
#include "image_blend_spv.h"
#include "rgba_to_nv12_spv.h"
#include "vector_sdf_points_vert_spv.h"
#include "vector_sdf_points_frag_spv.h"
#include "vector_sdf_lines_vert_spv.h"
#include "vector_sdf_lines_frag_spv.h"
#include "vector_mesh_vert_spv.h"
#include "vector_mesh_frag_spv.h"
#include "vector_path_fill_vert_spv.h"
#include "vector_path_fill_frag_spv.h"
#include "vector_path_sample_spv.h"

#include <cerrno>
#include <chrono>
#include <climits>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <dlfcn.h>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <pwd.h>
#include <thread>
#include <variant>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>

#include "nanovdb_tools_impl.h"

#include <imgui.h>
#include <imgui_impl_sdl3.h>
#include <map>
#include <imgui_impl_vulkan.h>

#include "include/core/SkAlphaType.h"
#include "include/core/SkBlendMode.h"
#include "include/core/SkBlurTypes.h"
#include "include/core/SkCanvas.h"
#include "include/core/SkColor.h"
#include "include/core/SkColorFilter.h"
#include "include/core/SkColorSpace.h"
#include "include/core/SkM44.h"
#include "include/core/SkColorType.h"
#include "include/core/SkData.h"
#include "include/core/SkImage.h"
#include "include/core/SkImageFilter.h"
#include "include/core/SkImageInfo.h"
#include "include/core/SkMaskFilter.h"
#include "include/core/SkMatrix.h"
#include "include/core/SkPaint.h"
#include "include/core/SkPath.h"
#include "include/core/SkPathBuilder.h"
#include "include/core/SkPathEffect.h"
#include "include/core/SkPathTypes.h"
#include "include/core/SkPicture.h"
#include "include/core/SkPictureRecorder.h"
#include "include/core/SkPoint.h"
#include "include/core/SkRect.h"
#include "include/core/SkRefCnt.h"
#include "include/core/SkSamplingOptions.h"
#include "include/core/SkScalar.h"
#include "include/core/SkShader.h"
#include "include/core/SkSpan.h"
#include "include/core/SkSurface.h"
#include "include/core/SkTileMode.h"
#include "include/effects/SkCornerPathEffect.h"
#include "include/effects/SkDashPathEffect.h"
#include "include/effects/SkDiscretePathEffect.h"
#include "include/effects/SkGradient.h"
#include "include/effects/SkHighContrastFilter.h"
#include "include/effects/SkImageFilters.h"
#include "include/effects/SkLumaColorFilter.h"
#include "include/effects/SkPerlinNoiseShader.h"
#include "include/effects/SkRuntimeEffect.h"
#include "include/effects/SkTrimPathEffect.h"
#include "include/gpu/GpuTypes.h"
#include "include/gpu/ganesh/GrBackendSurface.h"
#include "include/gpu/ganesh/GrDirectContext.h"
#include "include/gpu/ganesh/GrTypes.h"
#include "include/gpu/ganesh/SkSurfaceGanesh.h"
#include "include/gpu/ganesh/vk/GrVkBackendSurface.h"
#include "include/gpu/ganesh/vk/GrVkDirectContext.h"
#include "include/gpu/ganesh/vk/GrVkTypes.h"
#include "include/gpu/vk/VulkanBackendContext.h"
#include "include/gpu/vk/VulkanExtensions.h"
#include "include/gpu/vk/VulkanMemoryAllocator.h"
#include "include/gpu/vk/VulkanTypes.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

module stucanvas.graphics;

import vortex;


#include "graphics_hub_internal.h"

namespace stucanvas::graphics {

namespace {

} // namespace

GpuImageHandle GraphicsHub::drawVector(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::art::ArtStore* artPtr,
    const VectorSceneConfig& config) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::drawVector: null hub");
    }
    if (!impl_->shaderObjectEnabled || impl_->vectorPointVert == VK_NULL_HANDLE) {
        throw std::runtime_error("GraphicsHub::drawVector: Vector VK_EXT_shader_object pipelines not active");
    }
    static const stucanvas::art::ArtStore kEmptyArt{};
    const auto& art = artPtr ? *artPtr : kEmptyArt;

    auto xformPt = [](const Mat4dColMajor& m, double x, double y, double z) -> std::array<double, 3> {
        return {
            m.cols[0] * x + m.cols[4] * y + m.cols[8] * z + m.cols[12],
            m.cols[1] * x + m.cols[5] * y + m.cols[9] * z + m.cols[13],
            m.cols[2] * x + m.cols[6] * y + m.cols[10] * z + m.cols[14],
        };
    };

    // Pass 1: Resolve FBIP geometry variants & f64 global centroid
    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    std::size_t sampleCount = 0;

    enum class VecKind : std::uint8_t { Vector, PointCloud3d, Polyline3d, Mesh3d };
    struct ResolvedItem {
        VecKind kind{VecKind::Mesh3d};
        const stucanvas::modeling::Vector* vector{nullptr};
        const stucanvas::modeling::PointCloud3d* cloud3{nullptr};
        const stucanvas::modeling::Polyline3d* poly3{nullptr};
        stucanvas::modeling::Mesh3d mesh3{};
        Mat4dColMajor model;
        stucanvas::art::VectorArtNode art;
        bool hasArtOverride{false};
        bool isCustom{false};
        stucanvas::art::CustomShaderArtNode customArt{};
    };
    std::vector<ResolvedItem> resolved;
    resolved.reserve(config.items.size());

    auto accum = [&](const std::array<double, 3>& p) {
        sumX += p[0]; sumY += p[1]; sumZ += p[2];
        ++sampleCount;
    };

    for (const auto& item : config.items) {
        std::visit([&](const auto& g) {
            using T = std::decay_t<decltype(g)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                throw std::invalid_argument("GraphicsHub::drawVector: empty DrawGeometryVariant");
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::Vector>) {
                const stucanvas::art::VectorArtNode* vArt = nullptr;
                stucanvas::art::VectorArtNode resolvedArt{};
                bool hasArt = false;
                if (item.overrideVectorArtId != 0U) {
                    vArt = art.findVectorArt(item.overrideVectorArtId);
                    if (vArt) { resolvedArt = *vArt; hasArt = true; }
                } else if (g.art().inlineVectorArt.has_value()) {
                    resolvedArt = *g.art().inlineVectorArt;
                    hasArt = true;
                } else if (g.art().vectorArtId != 0U) {
                    vArt = art.findVectorArt(g.art().vectorArtId);
                    if (vArt) { resolvedArt = *vArt; hasArt = true; }
                }
                resolved.push_back(ResolvedItem{
                    VecKind::Vector, &g, nullptr, nullptr, {}, item.modelMatrixColMajor,
                    resolvedArt, hasArt, false, {}});
                const auto& canvas = g.asset();
                const auto addPoint = [&](const auto& p) { accum(xformPt(item.modelMatrixColMajor, p.x, p.y, p.z)); };
                for (const auto& cloud : canvas.pointClouds) for (const auto& p : cloud.points) addPoint(p);
                for (const auto& mesh : canvas.meshes) for (const auto& p : mesh.positions) addPoint(p);
                for (const auto& draw : canvas.draws) {
                    for (const auto& cmd : draw.segments) accum(xformPt(item.modelMatrixColMajor, cmd.p0.x, cmd.p0.y, cmd.p0.z));
                }
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::SvgX2d>) {
                throw std::invalid_argument("GraphicsHub::drawVector: SvgX2d is rendered via Skia; convert with .toVector() for Vector 3D");
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::Mesh3d> ||
                                 std::is_same_v<T, stucanvas::modeling::Brep3d> ||
                                 std::is_same_v<T, stucanvas::modeling::Volume3d>) {
                std::uint32_t vArtId = item.overrideVectorArtId;
                const bool useInline = (vArtId == 0U) && g.art().inlineVectorArt.has_value();
                if (!useInline && vArtId == 0) {
                    vArtId = (g.art().customShaderArtId != 0) ? g.art().customShaderArtId : g.art().vectorArtId;
                }
                stucanvas::modeling::Mesh3d m = [&]() {
                    if constexpr (std::is_same_v<T, stucanvas::modeling::Brep3d>) return g.tessellate();
                    else if constexpr (std::is_same_v<T, stucanvas::modeling::Volume3d>) return g.toMesh();
                    else return g;
                }();
                const auto* cArt = useInline ? nullptr : art.findCustomShaderArt(vArtId);
                const auto* vArt = useInline ? &*g.art().inlineVectorArt : (cArt ? nullptr : art.findVectorArt(vArtId));
                if (!cArt && !vArt) {
                    throw std::invalid_argument("GraphicsHub::drawVector: missing or invalid VectorArtNode / CustomShaderArtNode");
                }
                const auto& pos = m.rawPositions();
                if (!pos.empty()) {
                    const auto tp = m.pendingTransform().transformPoint({pos[0], pos[1], pos[2]});
                    accum(xformPt(item.modelMatrixColMajor, tp.x, tp.y, tp.z));
                }
                resolved.push_back(ResolvedItem{
                    VecKind::Mesh3d, nullptr, nullptr, nullptr, std::move(m),
                    item.modelMatrixColMajor, vArt ? *vArt : stucanvas::art::VectorArtNode{},
                    vArt != nullptr, cArt != nullptr, cArt ? *cArt : stucanvas::art::CustomShaderArtNode{}
                });
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::PointCloud3d>) {
                const auto* vArt = (item.overrideVectorArtId == 0U && g.art().inlineVectorArt.has_value())
                    ? &*g.art().inlineVectorArt
                    : art.findVectorArt(item.overrideVectorArtId != 0 ? item.overrideVectorArtId : g.art().vectorArtId);
                if (!vArt) throw std::invalid_argument("GraphicsHub::drawVector: missing VectorArtNode for PointCloud3d");
                if (!g.points().empty()) accum(xformPt(item.modelMatrixColMajor, g.points()[0].x, g.points()[0].y, g.points()[0].z));
                resolved.push_back(ResolvedItem{VecKind::PointCloud3d, nullptr, &g, nullptr, {}, item.modelMatrixColMajor, *vArt, true, false, {}});
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::Polyline3d>) {
                const auto* vArt = (item.overrideVectorArtId == 0U && g.art().inlineVectorArt.has_value())
                    ? &*g.art().inlineVectorArt
                    : art.findVectorArt(item.overrideVectorArtId != 0 ? item.overrideVectorArtId : g.art().vectorArtId);
                if (!vArt) throw std::invalid_argument("GraphicsHub::drawVector: missing VectorArtNode for Polyline3d");
                if (!g.points().empty()) accum(xformPt(item.modelMatrixColMajor, g.points()[0].x, g.points()[0].y, g.points()[0].z));
                resolved.push_back(ResolvedItem{VecKind::Polyline3d, nullptr, nullptr, &g, {}, item.modelMatrixColMajor, *vArt, true, false, {}});
            }
        }, item.geometry);
    }

    const double cx = sampleCount > 0 ? (sumX / static_cast<double>(sampleCount)) : 0.0;
    const double cy = sampleCount > 0 ? (sumY / static_cast<double>(sampleCount)) : 0.0;
    const double cz = sampleCount > 0 ? (sumZ / static_cast<double>(sampleCount)) : 0.0;

    // Normalize VP matrix by T(+C) in f64 before casting to f32: vpNorm = vp * T(cx, cy, cz)
    const Mat4dColMajor& vp = config.viewProjectionMatrixColMajor;
    Mat4dColMajor vpNorm = vp;
    for (std::size_t row = 0; row < 4U; ++row) {
        vpNorm.cols[12U + row] = vp.cols[0U + row] * cx + vp.cols[4U + row] * cy +
                                 vp.cols[8U + row] * cz + vp.cols[12U + row];
    }

    const GpuImageHandle target = impl_->acquirePooledImage(width, height, 1);
    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderVector3D;
    task.msaaSamples = impl_->resolveMsaaSamples(config.msaaSamples);
    task.target = target;
    task.assignedTimeline = ++impl_->nextTimelineVal;

    auto& vpOut = task.vectorPayload;
    for (int i = 0; i < 16; ++i) {
        vpOut.vp[static_cast<std::size_t>(i)] = static_cast<float>(vpNorm.cols[static_cast<std::size_t>(i)]);
    }
    vpOut.camPos = {
        static_cast<float>(config.cameraPosition.x - cx),
        static_cast<float>(config.cameraPosition.y - cy),
        static_cast<float>(config.cameraPosition.z - cz),
    };
    vpOut.lightDir = {
        static_cast<float>(config.lightDirection.x),
        static_cast<float>(config.lightDirection.y),
        static_cast<float>(config.lightDirection.z),
    };
    vpOut.ambientColorLinearRgb = {
        config.ambientColorLinearRgb[0] * config.ambientIntensityScale,
        config.ambientColorLinearRgb[1] * config.ambientIntensityScale,
        config.ambientColorLinearRgb[2] * config.ambientIntensityScale,
    };
    vpOut.clearColor = config.clearColor;
    auto pushGpuLight = [&](float kind, float px, float py, float pz,
                            float r, float g, float b, float intensity, float range) {
        vpOut.lights.push_back(px);
        vpOut.lights.push_back(py);
        vpOut.lights.push_back(pz);
        vpOut.lights.push_back(kind);
        vpOut.lights.push_back(r);
        vpOut.lights.push_back(g);
        vpOut.lights.push_back(b);
        vpOut.lights.push_back(intensity);
        vpOut.lights.push_back(range);
        vpOut.lights.push_back(0.0f);
        vpOut.lights.push_back(0.0f);
        vpOut.lights.push_back(0.0f);
        ++vpOut.lightCount;
    };
    if (config.lights.empty()) {
        pushGpuLight(0.0f, vpOut.lightDir[0], vpOut.lightDir[1], vpOut.lightDir[2],
                     1.0f, 1.0f, 1.0f, 1.0f, 100.0f);
    } else {
        for (const auto& lt : config.lights) {
            if (lt.kind == VectorLightKind::Directional) {
                pushGpuLight(0.0f,
                             static_cast<float>(lt.direction.x),
                             static_cast<float>(lt.direction.y),
                             static_cast<float>(lt.direction.z),
                             lt.color[0], lt.color[1], lt.color[2], lt.intensity, lt.range);
            } else {
                pushGpuLight(1.0f,
                             static_cast<float>(lt.position.x - cx),
                             static_cast<float>(lt.position.y - cy),
                             static_cast<float>(lt.position.z - cz),
                             lt.color[0], lt.color[1], lt.color[2], lt.intensity, lt.range);
            }
        }
    }

    // Pass 2: Build normalized f32 GPU batches (Points, Lines, Mesh)
    for (const auto& r : resolved) {
        using BK = Impl::PendingTask::VectorBatch::Kind;
        Impl::PendingTask::VectorBatch batch{};
        batch.art = r.art;

        auto pushPoint = [&](double x, double y, double z, float u) {
            const auto wp = xformPt(r.model, x, y, z);
            batch.data.push_back(static_cast<float>(wp[0] - cx));
            batch.data.push_back(static_cast<float>(wp[1] - cy));
            batch.data.push_back(static_cast<float>(wp[2] - cz));
            batch.data.push_back(u);
            ++batch.count;
        };
        auto pushSeg = [&](double px, double py, double pz, bool hasPrev,
                           double x0, double y0, double z0, float u0,
                           double x1, double y1, double z1, float u1,
                           double nx, double ny, double nz, bool hasNext) {
            const auto prev = xformPt(r.model, px, py, pz);
            const auto a = xformPt(r.model, x0, y0, z0);
            const auto b = xformPt(r.model, x1, y1, z1);
            const auto next = xformPt(r.model, nx, ny, nz);
            batch.data.push_back(static_cast<float>(prev[0] - cx));
            batch.data.push_back(static_cast<float>(prev[1] - cy));
            batch.data.push_back(static_cast<float>(prev[2] - cz));
            batch.data.push_back(u0);
            batch.data.push_back(static_cast<float>(a[0] - cx));
            batch.data.push_back(static_cast<float>(a[1] - cy));
            batch.data.push_back(static_cast<float>(a[2] - cz));
            batch.data.push_back(u1);
            batch.data.push_back(static_cast<float>(b[0] - cx));
            batch.data.push_back(static_cast<float>(b[1] - cy));
            batch.data.push_back(static_cast<float>(b[2] - cz));
            batch.data.push_back(hasPrev ? 1.0f : 0.0f);
            batch.data.push_back(static_cast<float>(next[0] - cx));
            batch.data.push_back(static_cast<float>(next[1] - cy));
            batch.data.push_back(static_cast<float>(next[2] - cz));
            batch.data.push_back(hasNext ? 1.0f : 0.0f);
            ++batch.count;
        };

        auto emitMeshTri = [&](const std::array<double, 3>& p0,
                               const std::array<double, 3>& p1,
                               const std::array<double, 3>& p2,
                               float u0, float v0, float u1, float v1, float u2, float v2,
                               const std::array<float, 4>& c0 = {1.0f, 1.0f, 1.0f, 1.0f},
                               const std::array<float, 4>& c1 = {1.0f, 1.0f, 1.0f, 1.0f},
                               const std::array<float, 4>& c2 = {1.0f, 1.0f, 1.0f, 1.0f}) {
            const double e1x = p1[0] - p0[0], e1y = p1[1] - p0[1], e1z = p1[2] - p0[2];
            const double e2x = p2[0] - p0[0], e2y = p2[1] - p0[1], e2z = p2[2] - p0[2];
            double nx = e1y * e2z - e1z * e2y;
            double ny = e1z * e2x - e1x * e2z;
            double nz = e1x * e2y - e1y * e2x;
            const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nlen > 1e-12) { nx /= nlen; ny /= nlen; nz /= nlen; } else { nx = 0; ny = 1; nz = 0; }
            const std::uint32_t base = static_cast<std::uint32_t>(batch.data.size() / 16U);
            auto pushV = [&](const std::array<double, 3>& p, float u, float v, const std::array<float, 4>& col) {
                batch.data.push_back(static_cast<float>(p[0] - cx));
                batch.data.push_back(static_cast<float>(p[1] - cy));
                batch.data.push_back(static_cast<float>(p[2] - cz));
                batch.data.push_back(0.0f);
                batch.data.push_back(static_cast<float>(nx));
                batch.data.push_back(static_cast<float>(ny));
                batch.data.push_back(static_cast<float>(nz));
                batch.data.push_back(0.0f);
                batch.data.push_back(u);
                batch.data.push_back(v);
                batch.data.push_back(0.0f);
                batch.data.push_back(0.0f);
                batch.data.push_back(col[0]);
                batch.data.push_back(col[1]);
                batch.data.push_back(col[2]);
                batch.data.push_back(col[3]);
            };
            pushV(p0, u0, v0, c0);
            pushV(p1, u1, v1, c1);
            pushV(p2, u2, v2, c2);
            batch.indices.push_back(base + 0);
            batch.indices.push_back(base + 1);
            batch.indices.push_back(base + 2);
            batch.count += 3U;
        };
        if (r.kind == VecKind::Vector) {
            using stucanvas::modeling::Point3d;
            using stucanvas::modeling::VectorPathVerb;
            const auto color = [](stucanvas::svgx::SvgXColor value) {
                return std::array{value.r / 255.f, value.g / 255.f, value.b / 255.f, value.a / 255.f};
            };
            const auto world = [&](const Point3d& p) { return xformPt(r.model, p.x, p.y, p.z); };
            const auto direction = [&](const Point3d& p) {
                auto q = world(p);
                for (std::size_t k = 0; k < 3; ++k) q[k] -= r.model.cols[12 + k];
                return q;
            };
            const auto& canvas = r.vector->asset();
            for (const auto& mesh : canvas.meshes) {
                batch = {};
                batch.kind = BK::Mesh;
                batch.art = r.hasArtOverride ? r.art : mesh.style;
                const bool hasVCol = (mesh.vertexColors.size() >= mesh.positions.size() * 4U);
                double mnX = 1e30, mxX = -1e30, mnZ = 1e30, mxZ = -1e30;
                for (const auto& p : mesh.positions) {
                    mnX = std::min(mnX, p.x); mxX = std::max(mxX, p.x);
                    mnZ = std::min(mnZ, p.z); mxZ = std::max(mxZ, p.z);
                }
                const double spX = std::max(1e-6, mxX - mnX);
                const double spZ = std::max(1e-6, mxZ - mnZ);
                auto vertCol = [&](std::uint32_t vi) -> std::array<float, 4> {
                    if (!hasVCol) return {1.0f, 1.0f, 1.0f, 1.0f};
                    const std::size_t k = static_cast<std::size_t>(vi) * 4U;
                    return {mesh.vertexColors[k], mesh.vertexColors[k + 1U], mesh.vertexColors[k + 2U], mesh.vertexColors[k + 3U]};
                };
                for (std::size_t i = 0; i + 2U < mesh.indices.size(); i += 3U) {
                    const std::uint32_t i0 = mesh.indices[i];
                    const std::uint32_t i1 = mesh.indices[i + 1U];
                    const std::uint32_t i2 = mesh.indices[i + 2U];
                    const auto& q0 = mesh.positions[i0];
                    const auto& q1 = mesh.positions[i1];
                    const auto& q2 = mesh.positions[i2];
                    emitMeshTri(world(q0), world(q1), world(q2),
                                static_cast<float>((q0.x - mnX) / spX), static_cast<float>((q0.z - mnZ) / spZ),
                                static_cast<float>((q1.x - mnX) / spX), static_cast<float>((q1.z - mnZ) / spZ),
                                static_cast<float>((q2.x - mnX) / spX), static_cast<float>((q2.z - mnZ) / spZ),
                                vertCol(i0), vertCol(i1), vertCol(i2));
                }
                if (batch.count) vpOut.batches.push_back(std::move(batch));
            }
            for (const auto& cloud : canvas.pointClouds) {
                batch = {};
                batch.kind = BK::Points;
                batch.art = r.hasArtOverride ? r.art : cloud.style;
                for (std::size_t pi = 0; pi < cloud.points.size(); ++pi) {
                    const float u = cloud.points.size() > 1U
                        ? static_cast<float>(pi) / static_cast<float>(cloud.points.size() - 1U)
                        : 0.5f;
                    pushPoint(cloud.points[pi].x, cloud.points[pi].y, cloud.points[pi].z, u);
                }
                if (batch.count) vpOut.batches.push_back(std::move(batch));
            }
            for (const auto& draw : canvas.draws) {
                batch = {};
                batch.kind = BK::Path;
                if (r.hasArtOverride) {
                    batch.art = r.art;
                    batch.art.enableLighting = false;
                    batch.art.aaFeatherPx = std::max(0.5f, r.art.aaFeatherPx);
                    if (batch.art.strokeWidthPx <= 0.0f) {
                        batch.art.strokeWidthPx = static_cast<float>(draw.style.strokeWidth);
                    }
                } else {
                    batch.art.enableLighting = false;
                    batch.art.aaFeatherPx = 0.5f;
                    batch.art.strokeWidthPx = static_cast<float>(draw.style.strokeWidth);
                    batch.art.primaryColor = draw.style.stroke ? color(*draw.style.stroke) : std::array<float, 4>{};
                }
                batch.hasPathFill = draw.style.fill && draw.style.fill->a != 0;
                batch.strokeProgress = static_cast<float>(std::clamp(draw.strokeProgress, 0.0, 1.0));
                batch.strokeCap = draw.style.strokeCap;
                const bool hasVisibleStroke = batch.strokeProgress > 0.0f &&
                    batch.art.primaryColor[3] > 0.0f && batch.art.strokeWidthPx > 0.0f;
                if (!batch.hasPathFill && !hasVisibleStroke) continue;
                if (batch.hasPathFill) {
                    const auto on = world(draw.planeOrigin);
                    const auto u = direction(draw.planeU), v = direction(draw.planeV);
                    batch.pathOrigin = {static_cast<float>(on[0] - cx), static_cast<float>(on[1] - cy), static_cast<float>(on[2] - cz), 0};
                    for (std::size_t k = 0; k < 3; ++k) {
                        batch.pathU[k] = static_cast<float>(u[k]);
                        batch.pathV[k] = static_cast<float>(v[k]);
                    }
                    for (std::size_t k = 0; k < 4; ++k) batch.pathBounds[k] = static_cast<float>(draw.planeBounds[k]);
                    batch.pathFill = color(*draw.style.fill);
                    batch.pathFillRule = draw.style.fillRule == stucanvas::svgx::SvgXFillRule::EvenOdd ? 1U : 0U;
                }
                const auto append = [&](const Point3d& p, float scalar) {
                    const auto q = world(p);
                    batch.data.insert(batch.data.end(), {static_cast<float>(q[0] - cx), static_cast<float>(q[1] - cy),
                                                        static_cast<float>(q[2] - cz), scalar});
                };
                Point3d current{}, first{};
                std::size_t contourStart = 0;
                for (std::size_t i = 0; i < draw.segments.size(); ++i) {
                    const auto& seg = draw.segments[i];
                    if (seg.verb == VectorPathVerb::MoveTo) {
                        current = first = seg.p0;
                        contourStart = batch.data.size();
                        continue;
                    }
                    auto end = seg.p0;
                    if (seg.verb == VectorPathVerb::QuadTo || seg.verb == VectorPathVerb::ConicTo) end = seg.p1;
                    if (seg.verb == VectorPathVerb::CubicTo) end = seg.p2;
                    if (seg.verb == VectorPathVerb::Close) end = first;
                    const bool joinsPrevious = batch.data.size() != contourStart;
                    const bool closes = seg.verb == VectorPathVerb::Close;
                    const bool joinsNext = !closes && i + 1 < draw.segments.size() &&
                        draw.segments[i + 1].verb != VectorPathVerb::MoveTo;
                    // The two unused .w values carry contour adjacency, not sampled geometry.
                    append(current, joinsPrevious ? 1.f : (closes ? 2.f : 0.f));
                    if (closes) batch.data[contourStart + 3U] = 2.f;
                    append(current, seg.verb == VectorPathVerb::Close ? 1.f : static_cast<float>(seg.verb));
                    append(seg.p0, static_cast<float>(seg.weight));
                    append(seg.p1, 0);
                    append(end, closes ? 2.f : (joinsNext ? 1.f : 0.f));
                    current = end;
                    ++batch.count;
                }
                if (batch.count != 0) vpOut.batches.push_back(std::move(batch));
            }
            continue;
        }

        if (r.kind == VecKind::PointCloud3d) {
            batch.kind = BK::Points;
            const auto& pts = r.cloud3->points();
            batch.data.reserve(pts.size() * 4U);
            for (std::size_t i = 0; i < pts.size(); ++i) {
                const float u = pts.size() > 1 ? static_cast<float>(i) / static_cast<float>(pts.size() - 1U) : 0.0f;
                pushPoint(pts[i].x, pts[i].y, pts[i].z, u);
            }
        } else if (r.kind == VecKind::Polyline3d) {
            batch.kind = BK::Lines;
            const auto& pts = r.poly3->points();
            if (pts.size() >= 2U) {
                const bool closed = (pts.size() >= 3U) &&
                    (std::abs(pts.front().x - pts.back().x) +
                     std::abs(pts.front().y - pts.back().y) +
                     std::abs(pts.front().z - pts.back().z) < 1e-6);
                batch.data.reserve((pts.size() - 1U) * 16U);
                for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                    const float u0 = static_cast<float>(i) / static_cast<float>(pts.size() - 1U);
                    const float u1 = static_cast<float>(i + 1U) / static_cast<float>(pts.size() - 1U);
                    const bool hasPrev = (i > 0U) || closed;
                    const bool hasNext = (i + 2U < pts.size()) || closed;
                    const auto& pPrev = (i > 0U) ? pts[i - 1U] : (closed ? pts[pts.size() - 2U] : pts[0]);
                    const auto& pNext = (i + 2U < pts.size()) ? pts[i + 2U] : (closed ? pts[1] : pts[pts.size() - 1U]);
                    pushSeg(pPrev.x, pPrev.y, pPrev.z, hasPrev,
                            pts[i].x, pts[i].y, pts[i].z, u0,
                            pts[i + 1U].x, pts[i + 1U].y, pts[i + 1U].z, u1,
                            pNext.x, pNext.y, pNext.z, hasNext);
                }
            }
        } else if (r.kind == VecKind::Mesh3d) {
            batch.kind = r.isCustom ? BK::CustomMesh : BK::Mesh;
            batch.customArt = r.customArt;
            const auto posVec = r.mesh3.positions();
            const auto& idxVec = r.mesh3.indices();
            const std::uint32_t vCount = static_cast<std::uint32_t>(posVec.size() / 3U);
            const std::uint32_t tCount = static_cast<std::uint32_t>(idxVec.size() / 3U);
            const double* pPtr = posVec.data();
            const std::uint32_t* iPtr = idxVec.data();
            if (tCount > 0 && pPtr != nullptr && iPtr != nullptr) {
                batch.data.reserve(tCount * 48U);
                batch.indices.reserve(tCount * 3U);
                const auto& vColors = r.mesh3.vertexColors();
                const bool hasVColors = (vColors.size() >= static_cast<std::size_t>(vCount) * 4U);
                std::vector<float> cornerNormals;
                Impl::computeCreaseSplitCornerNormals(
                    pPtr, vCount, iPtr, tCount, cornerNormals);

                // Transform normal by cofactor (inverse-transpose) of model upper-3x3 to preserve non-uniform scale normals
                const double* mCols = r.model.cols.data();
                const double c00 = mCols[5] * mCols[10] - mCols[6] * mCols[9];
                const double c01 = mCols[6] * mCols[8]  - mCols[4] * mCols[10];
                const double c02 = mCols[4] * mCols[9]  - mCols[5] * mCols[8];
                const double c10 = mCols[2] * mCols[9]  - mCols[1] * mCols[10];
                const double c11 = mCols[0] * mCols[10] - mCols[2] * mCols[8];
                const double c12 = mCols[1] * mCols[8]  - mCols[0] * mCols[9];
                const double c20 = mCols[1] * mCols[6]  - mCols[2] * mCols[5];
                const double c21 = mCols[2] * mCols[4]  - mCols[0] * mCols[6];
                const double c22 = mCols[0] * mCols[5]  - mCols[1] * mCols[4];
                auto xformNormal = [&](float nx, float ny, float nz) -> std::array<float, 3> {
                    const double tx = c00 * nx + c10 * ny + c20 * nz;
                    const double ty = c01 * nx + c11 * ny + c21 * nz;
                    const double tz = c02 * nx + c12 * ny + c22 * nz;
                    const double len = std::sqrt(tx * tx + ty * ty + tz * tz);
                    if (len > 1e-12) {
                        return {static_cast<float>(tx / len), static_cast<float>(ty / len), static_cast<float>(tz / len)};
                    }
                    return {nx, ny, nz};
                };

                // Simple normalized UV from bounding box XZ
                double minX = 1e30, maxX = -1e30, minZ = 1e30, maxZ = -1e30;
                for (std::uint32_t vi = 0; vi < vCount; ++vi) {
                    const double px = pPtr[vi * 3 + 0];
                    const double pz = pPtr[vi * 3 + 2];
                    minX = std::min(minX, px); maxX = std::max(maxX, px);
                    minZ = std::min(minZ, pz); maxZ = std::max(maxZ, pz);
                }
                const double spanX = std::max(1e-6, maxX - minX);
                const double spanZ = std::max(1e-6, maxZ - minZ);
                for (std::uint32_t ti = 0; ti < tCount; ++ti) {
                    const std::uint32_t base = static_cast<std::uint32_t>(batch.data.size() / 16U);
                    for (std::uint32_t c = 0; c < 3U; ++c) {
                        const std::uint32_t vi = iPtr[ti * 3U + c];
                        const auto pos = xformPt(r.model, pPtr[vi * 3 + 0], pPtr[vi * 3 + 1], pPtr[vi * 3 + 2]);
                        const std::size_t nIdx = (static_cast<std::size_t>(ti) * 3U + c) * 3U;
                        const auto nrm = xformNormal(cornerNormals[nIdx + 0U], cornerNormals[nIdx + 1U], cornerNormals[nIdx + 2U]);
                        const float u = static_cast<float>((pPtr[vi * 3 + 0] - minX) / spanX);
                        const float v = static_cast<float>((pPtr[vi * 3 + 2] - minZ) / spanZ);
                        batch.data.push_back(static_cast<float>(pos[0] - cx));
                        batch.data.push_back(static_cast<float>(pos[1] - cy));
                        batch.data.push_back(static_cast<float>(pos[2] - cz));
                        batch.data.push_back(0.0f);
                        batch.data.push_back(nrm[0]);
                        batch.data.push_back(nrm[1]);
                        batch.data.push_back(nrm[2]);
                        batch.data.push_back(0.0f);
                        batch.data.push_back(u);
                        batch.data.push_back(v);
                        batch.data.push_back(0.0f);
                        batch.data.push_back(0.0f);
                        if (hasVColors) {
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 0U]);
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 1U]);
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 2U]);
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 3U]);
                        } else {
                            batch.data.push_back(1.0f);
                            batch.data.push_back(1.0f);
                            batch.data.push_back(1.0f);
                            batch.data.push_back(1.0f);
                        }
                    }
                    batch.indices.push_back(base + 0);
                    batch.indices.push_back(base + 1);
                    batch.indices.push_back(base + 2);
                    batch.count += 3U;
                }
            }
        }
        if (batch.count > 0) {
            bool merged = false;
            if (batch.kind == BK::Mesh) {
                for (auto& prev : vpOut.batches) {
                    if (prev.kind == BK::Mesh && prev.art == batch.art) {
                        const std::uint32_t vOffset = static_cast<std::uint32_t>(prev.data.size() / 16U);
                        prev.data.insert(prev.data.end(), batch.data.begin(), batch.data.end());
                        prev.indices.reserve(prev.indices.size() + batch.indices.size());
                        for (const auto idx : batch.indices) {
                            prev.indices.push_back(idx + vOffset);
                        }
                        prev.count += batch.count;
                        merged = true;
                        break;
                    }
                }
            }
            if (!merged) {
                vpOut.batches.push_back(std::move(batch));
            }
        }
    }

    impl_->pendingTasks.push_back(std::move(task));
    return target;
}


} // namespace stucanvas::graphics
