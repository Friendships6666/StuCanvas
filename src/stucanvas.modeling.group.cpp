module;

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <numbers>
#include <random>
#include <span>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

module stucanvas.modeling;

#include "modeling_mirror.h"

namespace stucanvas::modeling {
namespace {

void expandBounds(Bounds3d& acc, bool& hasAny, const Bounds3d& b) noexcept {
    if (!hasAny) {
        acc = b;
        hasAny = true;
    } else {
        acc.minimum.x = std::min(acc.minimum.x, b.minimum.x);
        acc.minimum.y = std::min(acc.minimum.y, b.minimum.y);
        acc.minimum.z = std::min(acc.minimum.z, b.minimum.z);
        acc.maximum.x = std::max(acc.maximum.x, b.maximum.x);
        acc.maximum.y = std::max(acc.maximum.y, b.maximum.y);
        acc.maximum.z = std::max(acc.maximum.z, b.maximum.z);
    }
}

void expandPoint(Bounds3d& acc, bool& hasAny, Point3d p) noexcept {
    expandBounds(acc, hasAny, Bounds3d{.minimum = p, .maximum = p});
}

void accumulateItemBounds(const ModelGroupItem& item, Bounds3d& acc, bool& hasAny) {
    std::visit([&](const auto& v) {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Mesh3d>) {
            if (!v.empty()) expandBounds(acc, hasAny, v.bounds());
        } else if constexpr (std::is_same_v<T, Brep3d>) {
            if (!v.empty()) expandBounds(acc, hasAny, v.bounds());
        } else if constexpr (std::is_same_v<T, Volume3d>) {
            if (!v.empty()) expandBounds(acc, hasAny, Bounds3d{.minimum = v.boundsMin(), .maximum = v.boundsMax()});
        } else if constexpr (std::is_same_v<T, PointCloud3d>) {
            for (const auto& p : v.points()) expandPoint(acc, hasAny, p);
        } else if constexpr (std::is_same_v<T, Polyline3d>) {
            for (const auto& p : v.points()) expandPoint(acc, hasAny, p);
        } else if constexpr (std::is_same_v<T, Vector>) {
            if (!v.empty()) expandBounds(acc, hasAny, v.bounds());
        } else if constexpr (std::is_same_v<T, SvgX2d>) {
            const Rectangle2d b = v.bounds();
            if (b.maximum.x >= b.minimum.x && b.maximum.y >= b.minimum.y) {
                expandBounds(acc, hasAny, Bounds3d{
                    .minimum = {b.minimum.x, b.minimum.y, 0.0},
                    .maximum = {b.maximum.x, b.maximum.y, 0.0}
                });
            }
        } else if constexpr (std::is_same_v<T, std::shared_ptr<const ModelGroup>>) {
            if (v && !v->isEmpty()) expandBounds(acc, hasAny, v->bounds());
        }
    }, item);
}

ModelGroupItem translateItem(ModelGroupItem item, Point3d delta) {
    return std::visit([&](auto&& v) -> ModelGroupItem {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, SvgX2d>) {
            return std::move(v).translate({delta.x, delta.y});
        } else if constexpr (std::is_same_v<T, std::shared_ptr<const ModelGroup>>) {
            return v ? std::make_shared<const ModelGroup>(ModelGroup(*v).translate(delta)) : v;
        } else {
            return std::move(v).translate(delta);
        }
    }, std::move(item));
}

ModelGroupItem rotateItem(ModelGroupItem item, Point3d eulerDeg) {
    return std::visit([&](auto&& v) -> ModelGroupItem {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, SvgX2d>) {
            return std::move(v).rotate(eulerDeg.z);
        } else if constexpr (std::is_same_v<T, std::shared_ptr<const ModelGroup>>) {
            return v ? std::make_shared<const ModelGroup>(ModelGroup(*v).rotate(eulerDeg)) : v;
        } else {
            return std::move(v).rotate(eulerDeg);
        }
    }, std::move(item));
}

Mat4d makeAxisAngleAroundMat(const Line3d& axis, double angleDeg) noexcept {
    const double len = std::sqrt(axis.direction.x * axis.direction.x +
                                 axis.direction.y * axis.direction.y +
                                 axis.direction.z * axis.direction.z);
    const double ux = (len > 1e-12) ? (axis.direction.x / len) : 0.0;
    const double uy = (len > 1e-12) ? (axis.direction.y / len) : 1.0;
    const double uz = (len > 1e-12) ? (axis.direction.z / len) : 0.0;
    const double rad = angleDeg * (std::numbers::pi / 180.0);
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    const double t = 1.0 - c;

    Mat4d rotRowMajor = Mat4d::identity();
    rotRowMajor.rows[0] = t * ux * ux + c;      rotRowMajor.rows[1] = t * ux * uy - s * uz; rotRowMajor.rows[2]  = t * ux * uz + s * uy;
    rotRowMajor.rows[4] = t * ux * uy + s * uz; rotRowMajor.rows[5] = t * uy * uy + c;      rotRowMajor.rows[6]  = t * uy * uz - s * ux;
    rotRowMajor.rows[8] = t * ux * uz - s * uy; rotRowMajor.rows[9] = t * uy * uz + s * ux; rotRowMajor.rows[10] = t * uz * uz + c;

    Mat4d toOriginRowMajor = Mat4d::identity();
    toOriginRowMajor.rows[3] = -axis.origin.x; toOriginRowMajor.rows[7] = -axis.origin.y; toOriginRowMajor.rows[11] = -axis.origin.z;
    Mat4d fromOriginRowMajor = Mat4d::identity();
    fromOriginRowMajor.rows[3] = axis.origin.x; fromOriginRowMajor.rows[7] = axis.origin.y; fromOriginRowMajor.rows[11] = axis.origin.z;
    return fromOriginRowMajor * rotRowMajor * toOriginRowMajor;
}

Point3d axisAngleToEulerZYXDeg(Point3d axisDir, double angleDeg) noexcept {
    const Mat4d rotRowMajor = makeAxisAngleAroundMat(Line3d{.origin = {}, .direction = axisDir}, angleDeg);
    constexpr double kRadToDeg = 180.0 / std::numbers::pi;
    const double ry = std::asin(std::clamp(-rotRowMajor.rows[8], -1.0, 1.0));
    double rx = 0.0;
    double rz = 0.0;
    if (std::abs(std::cos(ry)) > 1e-9) {
        rx = std::atan2(rotRowMajor.rows[9], rotRowMajor.rows[10]);
        rz = std::atan2(rotRowMajor.rows[4], rotRowMajor.rows[0]);
    } else {
        rx = std::atan2(-rotRowMajor.rows[6], rotRowMajor.rows[5]);
        rz = 0.0;
    }
    return {rx * kRadToDeg, ry * kRadToDeg, rz * kRadToDeg};
}

ModelGroupItem rotateAroundItem(ModelGroupItem item, const Line3d& axis, double angleDeg) {
    return std::visit([&](auto&& v) -> ModelGroupItem {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Mesh3d> || std::is_same_v<T, Brep3d>) {
            return std::move(v).rotateAround(axis, angleDeg);
        } else if constexpr (std::is_same_v<T, Vector>) {
            return std::move(v).rotateAround(axis.origin, axis.direction, angleDeg);
        } else if constexpr (std::is_same_v<T, PointCloud3d> || std::is_same_v<T, Polyline3d>) {
            return std::move(v).transform(makeAxisAngleAroundMat(axis, angleDeg));
        } else if constexpr (std::is_same_v<T, SvgX2d>) {
            return std::move(v).rotateAround({axis.origin.x, axis.origin.y}, angleDeg);
        } else if constexpr (std::is_same_v<T, std::shared_ptr<const ModelGroup>>) {
            return v ? std::make_shared<const ModelGroup>(ModelGroup(*v).rotateAround(axis, angleDeg)) : v;
        } else {
            // Volume3d: exact Rodrigues -> ZYX Euler decomposition around axis.origin
            const Point3d euler = axisAngleToEulerZYXDeg(axis.direction, angleDeg);
            return std::move(v)
                .translate({-axis.origin.x, -axis.origin.y, -axis.origin.z})
                .rotate(euler)
                .translate(axis.origin);
        }
    }, std::move(item));
}

ModelGroupItem scaleItemUniform(ModelGroupItem item, double uniform) {
    return std::visit([&](auto&& v) -> ModelGroupItem {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, std::shared_ptr<const ModelGroup>>) {
            return v ? std::make_shared<const ModelGroup>(ModelGroup(*v).scale(uniform)) : v;
        } else {
            return std::move(v).scale(uniform);
        }
    }, std::move(item));
}

ModelGroupItem scaleItemNonUniform(ModelGroupItem item, Point3d factors) {
    return std::visit([&](auto&& v) -> ModelGroupItem {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Brep3d>) {
            if (std::abs(factors.x - factors.y) > 1e-9 || std::abs(factors.y - factors.z) > 1e-9) {
                throw std::invalid_argument("ModelGroup::scale: Brep3d only supports uniform scaling");
            }
            return std::move(v).scale(factors.x);
        } else if constexpr (std::is_same_v<T, SvgX2d>) {
            return std::move(v).scale(Point2d{factors.x, factors.y});
        } else if constexpr (std::is_same_v<T, std::shared_ptr<const ModelGroup>>) {
            return v ? std::make_shared<const ModelGroup>(ModelGroup(*v).scale(factors)) : v;
        } else {
            return std::move(v).scale(factors);
        }
    }, std::move(item));
}

ModelGroupItem mirrorItem(ModelGroupItem item, const Plane3d& plane) {
    return std::visit([&](auto&& v) -> ModelGroupItem {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, Mesh3d> || std::is_same_v<T, Brep3d>) {
            return std::move(v).mirror(plane);
        } else if constexpr (std::is_same_v<T, PointCloud3d> || std::is_same_v<T, Polyline3d>) {
            return std::move(v).transform(makePlaneMirrorMat(plane));
        } else if constexpr (std::is_same_v<T, std::shared_ptr<const ModelGroup>>) {
            return v ? std::make_shared<const ModelGroup>(ModelGroup(*v).mirror(plane)) : v;
        } else {
            throw std::invalid_argument("ModelGroup::mirror: unsupported item type in group (only Mesh3d, Brep3d, PointCloud3d, Polyline3d, and nested ModelGroup support arbitrary 3D plane mirror)");
        }
    }, std::move(item));
}

} // namespace

struct ModelGroup::Payload {
    std::vector<ModelGroupItem> items{};
};

const ModelGroup::Payload& ModelGroup::readData() const noexcept {
    static const Payload kEmpty{};
    return data_ ? *data_ : kEmpty;
}

ModelGroup::Payload& ModelGroup::mutableData() {
    if (!data_) {
        data_ = std::make_shared<Payload>();
    } else if (data_.use_count() > 1L) {
        data_ = std::make_shared<Payload>(*data_);
    }
    return *const_cast<Payload*>(data_.get());
}

bool ModelGroup::isEmpty() const noexcept {
    return !data_ || data_->items.empty();
}

std::size_t ModelGroup::count() const noexcept {
    return data_ ? data_->items.size() : 0U;
}

const std::vector<ModelGroupItem>& ModelGroup::items() const noexcept {
    return readData().items;
}

const ModelGroupItem& ModelGroup::at(std::size_t index) const {
    const auto& vec = readData().items;
    if (index >= vec.size()) {
        throw std::out_of_range("ModelGroup::at: index out of range");
    }
    return vec[index];
}

ModelGroup ModelGroup::add(this ModelGroup self, Mesh3d item) {
    self.mutableData().items.emplace_back(std::move(item));
    return self;
}
ModelGroup ModelGroup::add(this ModelGroup self, Brep3d item) {
    self.mutableData().items.emplace_back(std::move(item));
    return self;
}
ModelGroup ModelGroup::add(this ModelGroup self, Volume3d item) {
    self.mutableData().items.emplace_back(std::move(item));
    return self;
}
ModelGroup ModelGroup::add(this ModelGroup self, PointCloud3d item) {
    self.mutableData().items.emplace_back(std::move(item));
    return self;
}
ModelGroup ModelGroup::add(this ModelGroup self, Polyline3d item) {
    self.mutableData().items.emplace_back(std::move(item));
    return self;
}
ModelGroup ModelGroup::add(this ModelGroup self, Vector item) {
    self.mutableData().items.emplace_back(std::move(item));
    return self;
}
ModelGroup ModelGroup::add(this ModelGroup self, SvgX2d item) {
    self.mutableData().items.emplace_back(std::move(item));
    return self;
}
ModelGroup ModelGroup::add(this ModelGroup self, ModelGroup nested) {
    self.mutableData().items.emplace_back(std::make_shared<const ModelGroup>(std::move(nested)));
    return self;
}

ModelGroup ModelGroup::merge(this ModelGroup self, const ModelGroup& other) {
    if (other.isEmpty()) return self;
    auto& dst = self.mutableData().items;
    const auto& src = other.readData().items;
    dst.insert(dst.end(), src.begin(), src.end());
    return self;
}

ModelGroup ModelGroup::filter(this ModelGroup self, std::function<bool(const ModelGroupItem&)> pred) {
    if (!pred || self.isEmpty()) return self;
    ModelGroup out;
    for (const auto& it : self.readData().items) {
        if (pred(it)) out.mutableData().items.push_back(it);
    }
    return out;
}

ModelGroup ModelGroup::translate(this ModelGroup self, Point3d delta) {
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y) || !std::isfinite(delta.z)) {
        throw std::invalid_argument("ModelGroup::translate: delta must be finite");
    }
    if (self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) it = translateItem(std::move(it), delta);
    return self;
}

ModelGroup ModelGroup::rotate(this ModelGroup self, Point3d eulerDeg) {
    if (!std::isfinite(eulerDeg.x) || !std::isfinite(eulerDeg.y) || !std::isfinite(eulerDeg.z)) {
        throw std::invalid_argument("ModelGroup::rotate: euler angles must be finite");
    }
    if (self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) it = rotateItem(std::move(it), eulerDeg);
    return self;
}

ModelGroup ModelGroup::rotateAround(this ModelGroup self, const Line3d& axis, double angleDeg) {
    if (!std::isfinite(axis.origin.x) || !std::isfinite(axis.origin.y) || !std::isfinite(axis.origin.z) ||
        !std::isfinite(axis.direction.x) || !std::isfinite(axis.direction.y) || !std::isfinite(axis.direction.z) ||
        !std::isfinite(angleDeg)) {
        throw std::invalid_argument("ModelGroup::rotateAround: axis and angle must be finite");
    }
    const double dirLen2 = axis.direction.x * axis.direction.x +
                           axis.direction.y * axis.direction.y +
                           axis.direction.z * axis.direction.z;
    if (!(dirLen2 > 1e-24)) {
        throw std::invalid_argument("ModelGroup::rotateAround: axis direction must be non-zero");
    }
    if (self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) it = rotateAroundItem(std::move(it), axis, angleDeg);
    return self;
}

ModelGroup ModelGroup::scale(this ModelGroup self, double uniform) {
    if (!std::isfinite(uniform) || uniform == 0.0) {
        throw std::invalid_argument("ModelGroup::scale: uniform factor must be finite and non-zero");
    }
    if (self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) it = scaleItemUniform(std::move(it), uniform);
    return self;
}

ModelGroup ModelGroup::scale(this ModelGroup self, Point3d factors) {
    if (!std::isfinite(factors.x) || !std::isfinite(factors.y) || !std::isfinite(factors.z) ||
        factors.x == 0.0 || factors.y == 0.0 || factors.z == 0.0) {
        throw std::invalid_argument("ModelGroup::scale: factors must be finite and non-zero");
    }
    if (self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) it = scaleItemNonUniform(std::move(it), factors);
    return self;
}

ModelGroup ModelGroup::mirror(this ModelGroup self, const Plane3d& plane) {
    if (!std::isfinite(plane.origin.x) || !std::isfinite(plane.origin.y) || !std::isfinite(plane.origin.z) ||
        !std::isfinite(plane.normal.x) || !std::isfinite(plane.normal.y) || !std::isfinite(plane.normal.z)) {
        throw std::invalid_argument("ModelGroup::mirror: plane must be finite");
    }
    const double nLen2 = plane.normal.x * plane.normal.x +
                         plane.normal.y * plane.normal.y +
                         plane.normal.z * plane.normal.z;
    if (!(nLen2 > 1e-24)) {
        throw std::invalid_argument("ModelGroup::mirror: plane normal must be non-zero");
    }
    if (self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) it = mirrorItem(std::move(it), plane);
    return self;
}

ModelGroup ModelGroup::placeAt(this ModelGroup self, Point3d target) {
    if (self.isEmpty()) return self;
    const Point3d c = self.center();
    return std::move(self).translate({target.x - c.x, target.y - c.y, target.z - c.z});
}

ModelGroup ModelGroup::alignToGround(this ModelGroup self, double groundY) {
    if (self.isEmpty()) return self;
    const Bounds3d b = self.bounds();
    return std::move(self).translate({0.0, groundY - b.minimum.y, 0.0});
}

ModelGroup ModelGroup::centerOrigin(this ModelGroup self) {
    return std::move(self).placeAt({0.0, 0.0, 0.0});
}

ModelGroup ModelGroup::arrayLinear(this ModelGroup self, std::uint32_t count, Point3d step, double stepScale) {
    if (!std::isfinite(step.x) || !std::isfinite(step.y) || !std::isfinite(step.z) ||
        !std::isfinite(stepScale) || !(stepScale > 0.0)) {
        throw std::invalid_argument("ModelGroup::arrayLinear: step must be finite and stepScale must be positive");
    }
    if (count == 0U) return ModelGroup{};
    if (self.isEmpty() || count == 1U) return self;
    const ModelGroup proto = self;
    ModelGroup out;
    double curScale = 1.0;
    for (std::uint32_t i = 0; i < count; ++i) {
        ModelGroup inst = proto;
        if (std::abs(curScale - 1.0) > 1e-12) inst = std::move(inst).scale(curScale);
        inst = std::move(inst).translate({step.x * static_cast<double>(i),
                                          step.y * static_cast<double>(i),
                                          step.z * static_cast<double>(i)});
        out = std::move(out).merge(inst);
        curScale *= stepScale;
    }
    return out;
}

ModelGroup ModelGroup::arrayX(this ModelGroup self, std::uint32_t count, double stepMeters) {
    return std::move(self).arrayLinear(count, {stepMeters, 0.0, 0.0});
}

ModelGroup ModelGroup::arrayY(this ModelGroup self, std::uint32_t count, double stepMeters) {
    return std::move(self).arrayLinear(count, {0.0, stepMeters, 0.0});
}

ModelGroup ModelGroup::arrayZ(this ModelGroup self, std::uint32_t count, double stepMeters) {
    return std::move(self).arrayLinear(count, {0.0, 0.0, stepMeters});
}

ModelGroup ModelGroup::arrayGrid(this ModelGroup self, std::uint32_t nx, std::uint32_t ny, std::uint32_t nz, Point3d stepMeters) {
    return std::move(self)
        .arrayX(nx, stepMeters.x)
        .arrayY(ny, stepMeters.y)
        .arrayZ(nz, stepMeters.z);
}

ModelGroup ModelGroup::arrayRadial(this ModelGroup self, std::uint32_t count, const Line3d& axis, double totalAngleDeg) {
    if (!std::isfinite(totalAngleDeg)) {
        throw std::invalid_argument("ModelGroup::arrayRadial: totalAngleDeg must be finite");
    }
    if (count == 0U) return ModelGroup{};
    if (self.isEmpty() || count == 1U) return self;
    const ModelGroup proto = self;
    ModelGroup out;
    const double stepDeg = totalAngleDeg / static_cast<double>(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        ModelGroup inst = proto;
        if (i > 0U) inst = std::move(inst).rotateAround(axis, stepDeg * static_cast<double>(i));
        out = std::move(out).merge(inst);
    }
    return out;
}

ModelGroup ModelGroup::arrayAlongCurve(this ModelGroup self, std::span<const Point3d> curvePoints, std::uint32_t count, bool alignTangent) {
    if (count == 0U) return ModelGroup{};
    if (self.isEmpty() || curvePoints.size() < 2U) return self;
    std::vector<double> cumLen(curvePoints.size(), 0.0);
    for (std::size_t i = 1; i < curvePoints.size(); ++i) {
        const double dx = curvePoints[i].x - curvePoints[i - 1U].x;
        const double dy = curvePoints[i].y - curvePoints[i - 1U].y;
        const double dz = curvePoints[i].z - curvePoints[i - 1U].z;
        cumLen[i] = cumLen[i - 1U] + std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    const double totalLen = cumLen.back();
    if (totalLen <= 1e-12) return self;

    const ModelGroup proto = std::move(self).centerOrigin();
    ModelGroup out;
    auto& items=out.mutableData().items;
    if (proto.count()>items.max_size()/count)
        throw std::length_error("ModelGroup::arrayAlongCurve: too many items");
    items.reserve(proto.count()*count);
    const auto& a=curvePoints.front();
    const auto& b=curvePoints.back();
    const bool closed=a.x==b.x && a.y==b.y && a.z==b.z;
    // Distances are monotonic. Walk the polyline once, skipping zero-length
    // spans and avoiding a duplicate instance at the closing seam.
    std::size_t seg=0;
    for (std::uint32_t k=0;k<count;++k) {
        const double s=count==1 ? 0.5*totalLen : totalLen*static_cast<double>(k)/(closed ? count : count-1);
        while (seg+2<curvePoints.size() &&
               (cumLen[seg+1]<s || cumLen[seg+1]==cumLen[seg])) ++seg;
        const double segLen = std::max(1e-12, cumLen[seg + 1U] - cumLen[seg]);
        const double u = std::clamp((s - cumLen[seg]) / segLen, 0.0, 1.0);
        const Point3d p{
            curvePoints[seg].x + (curvePoints[seg + 1U].x - curvePoints[seg].x) * u,
            curvePoints[seg].y + (curvePoints[seg + 1U].y - curvePoints[seg].y) * u,
            curvePoints[seg].z + (curvePoints[seg + 1U].z - curvePoints[seg].z) * u,
        };
        ModelGroup inst = proto;
        if (alignTangent) {
            const double tx = curvePoints[seg + 1U].x - curvePoints[seg].x;
            const double ty = curvePoints[seg + 1U].y - curvePoints[seg].y;
            const double tz = curvePoints[seg + 1U].z - curvePoints[seg].z;
            const double tLen = std::sqrt(tx * tx + ty * ty + tz * tz);
            if (tLen > 1e-12) {
                const double nx = tx / tLen;
                const double ny = ty / tLen;
                const double nz = tz / tLen;
                // Align local +Z to tangent (nx, ny, nz): pitch around X, then yaw around Y (Ry * Rx)
                const double horiz = std::sqrt(nx * nx + nz * nz);
                const double pitchDeg = -std::atan2(ny, horiz) * (180.0 / std::numbers::pi);
                const double yawDeg = (horiz > 1e-12) ? (std::atan2(nx, nz) * (180.0 / std::numbers::pi)) : 0.0;
                inst = std::move(inst).rotate({pitchDeg, yawDeg, 0.0});
            }
        }
        inst = std::move(inst).translate(p);
        auto& placed=inst.mutableData().items;
        items.insert(items.end(),std::make_move_iterator(placed.begin()),std::make_move_iterator(placed.end()));
    }
    return out;
}

ModelGroup ModelGroup::scatterOn(this ModelGroup self, const Mesh3d& target, std::uint32_t count, std::uint32_t seed, double scaleMin, double scaleMax) {
    if (!std::isfinite(scaleMin) || !std::isfinite(scaleMax) || !(scaleMin > 0.0 && scaleMax > 0.0)) {
        throw std::invalid_argument("ModelGroup::scatterOn: scaleMin and scaleMax must be finite and positive");
    }
    if (count == 0U) return ModelGroup{};
    if (self.isEmpty() || target.empty()) return self;
    const auto pos = target.positions();
    const auto& idx = target.indices();
    const std::size_t triCount = idx.size() / 3U;
    if (triCount == 0U) return self;

    std::vector<double> cumArea(triCount, 0.0);
    double totalArea = 0.0;
    for (std::size_t t = 0; t < triCount; ++t) {
        const std::size_t i0 = idx[t * 3U + 0U] * 3U;
        const std::size_t i1 = idx[t * 3U + 1U] * 3U;
        const std::size_t i2 = idx[t * 3U + 2U] * 3U;
        const double ax = pos[i1] - pos[i0], ay = pos[i1 + 1U] - pos[i0 + 1U], az = pos[i1 + 2U] - pos[i0 + 2U];
        const double bx = pos[i2] - pos[i0], by = pos[i2 + 1U] - pos[i0 + 1U], bz = pos[i2 + 2U] - pos[i0 + 2U];
        const double cx = ay * bz - az * by, cy = az * bx - ax * bz, cz = ax * by - ay * bx;
        totalArea += 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
        cumArea[t] = totalArea;
    }
    if (totalArea <= 1e-15) return self;

    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    const double sLo = std::min(scaleMin, scaleMax);
    const double sHi = std::max(scaleMin, scaleMax);
    const ModelGroup proto = std::move(self).centerOrigin();
    ModelGroup out;

    for (std::uint32_t k = 0; k < count; ++k) {
        const double pick = u01(rng) * totalArea;
        const auto it = std::lower_bound(cumArea.begin(), cumArea.end(), pick);
        const std::size_t t = static_cast<std::size_t>(std::min<std::ptrdiff_t>(
            std::distance(cumArea.begin(), it), static_cast<std::ptrdiff_t>(triCount - 1U)));
        const double r1 = std::sqrt(u01(rng));
        const double r2 = u01(rng);
        const double w0 = 1.0 - r1;
        const double w1 = r1 * (1.0 - r2);
        const double w2 = r1 * r2;
        const std::size_t i0 = idx[t * 3U + 0U] * 3U;
        const std::size_t i1 = idx[t * 3U + 1U] * 3U;
        const std::size_t i2 = idx[t * 3U + 2U] * 3U;
        const Point3d p{
            pos[i0] * w0 + pos[i1] * w1 + pos[i2] * w2,
            pos[i0 + 1U] * w0 + pos[i1 + 1U] * w1 + pos[i2 + 1U] * w2,
            pos[i0 + 2U] * w0 + pos[i1 + 2U] * w1 + pos[i2 + 2U] * w2,
        };
        const double sc = sLo + (sHi - sLo) * u01(rng);
        const double yaw = u01(rng) * 360.0;
        ModelGroup inst = proto;
        if (std::abs(sc - 1.0) > 1e-9) inst = std::move(inst).scale(sc);
        inst = std::move(inst).rotate({0.0, yaw, 0.0}).translate(p);
        out = std::move(out).merge(inst);
    }
    return out;
}

ModelGroup ModelGroup::mapMeshes(this ModelGroup self, std::function<Mesh3d(Mesh3d)> fn) {
    if (!fn || self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) {
        if (auto* m = std::get_if<Mesh3d>(&it)) {
            *m = fn(std::move(*m));
        } else if (auto* gp = std::get_if<std::shared_ptr<const ModelGroup>>(&it)) {
            if (*gp) *gp = std::make_shared<const ModelGroup>(ModelGroup(**gp).mapMeshes(fn));
        }
    }
    return self;
}

ModelGroup ModelGroup::mapBreps(this ModelGroup self, std::function<Brep3d(Brep3d)> fn) {
    if (!fn || self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) {
        if (auto* b = std::get_if<Brep3d>(&it)) {
            *b = fn(std::move(*b));
        } else if (auto* gp = std::get_if<std::shared_ptr<const ModelGroup>>(&it)) {
            if (*gp) *gp = std::make_shared<const ModelGroup>(ModelGroup(**gp).mapBreps(fn));
        }
    }
    return self;
}

ModelGroup ModelGroup::mapVolumes(this ModelGroup self, std::function<Volume3d(Volume3d)> fn) {
    if (!fn || self.isEmpty()) return self;
    for (auto& it : self.mutableData().items) {
        if (auto* v = std::get_if<Volume3d>(&it)) {
            *v = fn(std::move(*v));
        } else if (auto* gp = std::get_if<std::shared_ptr<const ModelGroup>>(&it)) {
            if (*gp) *gp = std::make_shared<const ModelGroup>(ModelGroup(**gp).mapVolumes(fn));
        }
    }
    return self;
}

Bounds3d ModelGroup::bounds() const {
    Bounds3d acc{};
    bool hasAny = false;
    for (const auto& it : readData().items) {
        accumulateItemBounds(it, acc, hasAny);
    }
    return acc;
}

std::vector<ModelGroupItem> ModelGroup::flatten() const {
    std::vector<ModelGroupItem> out;
    // Traverse directly into one output buffer. A deep group must not copy
    // every descendant once per ancestor or exhaust the call stack.
    std::vector<std::span<const ModelGroupItem>> stack{items()};
    while (!stack.empty()) {
        auto& remaining=stack.back();
        if (remaining.empty()) {
            stack.pop_back();
            continue;
        }
        const auto& item=remaining.front();
        remaining=remaining.subspan(1);
        if (const auto* child=std::get_if<std::shared_ptr<const ModelGroup>>(&item)) {
            if (*child) stack.emplace_back((*child)->items());
        } else {
            out.push_back(item);
        }
    }
    return out;
}

Mesh3d ModelGroup::toMergedMesh(bool manifoldUnion, double brepLinearTol) const {
    const auto flat = flatten();
    std::vector<Mesh3d> parts;
    for (const auto& it : flat) {
        if (const auto* m = std::get_if<Mesh3d>(&it)) {
            if (!m->empty()) parts.push_back(*m);
        } else if (const auto* b = std::get_if<Brep3d>(&it)) {
            if (!b->empty()) parts.push_back(b->tessellate(brepLinearTol));
        } else if (const auto* v = std::get_if<Volume3d>(&it)) {
            if (!v->empty()) parts.push_back(v->toMesh());
        }
    }
    if (parts.empty()) return Mesh3d{};
    if (parts.size() == 1U) return parts[0];
    if (!manifoldUnion) {
        return Mesh3d::merge(parts);
    }
    // Balanced reduction keeps the first operand's binding and avoids
    // re-importing the entire growing union for each additional part.
    while (parts.size()>1) {
        std::size_t write=0;
        for (std::size_t i=0;i<parts.size();i+=2) {
            auto merged=std::move(parts[i]);
            if (i+1<parts.size())
                merged=std::move(merged).unite(parts[i+1],MeshBooleanMode::FastManifold);
            parts[write++]=std::move(merged);
        }
        parts.resize(write);
    }
    return std::move(parts.front());
}

Brep3d ModelGroup::toBrepCompound() const {
    const auto flat = flatten();
    std::vector<Brep3d> parts;
    for (const auto& it : flat) {
        if (const auto* b = std::get_if<Brep3d>(&it)) {
            if (!b->empty()) parts.push_back(*b);
        }
    }
    if (parts.empty()) return Brep3d{};
    if (parts.size() == 1U) return parts[0];
    return Brep3d::compound(parts);
}

Volume3d ModelGroup::toUnitedVolume(double voxelSize) const {
    if (!std::isfinite(voxelSize) || !(voxelSize > 0.0)) {
        throw std::invalid_argument("ModelGroup::toUnitedVolume: voxelSize must be finite and positive");
    }
    const auto flat = flatten();
    Volume3d acc{};
    bool hasVol = false;
    auto appendVol = [&](const Volume3d& v) {
        if (v.empty()) return;
        if (!hasVol) {
            acc = v;
            hasVol = true;
        } else {
            acc = std::move(acc).unite(v);
        }
    };
    for (const auto& it : flat) {
        if (const auto* v = std::get_if<Volume3d>(&it)) {
            appendVol(*v);
        } else if (const auto* m = std::get_if<Mesh3d>(&it)) {
            if (!m->empty()) appendVol(m->toVolume(voxelSize));
        } else if (const auto* b = std::get_if<Brep3d>(&it)) {
            if (!b->empty()) appendVol(b->toVolume(voxelSize));
        }
    }
    return acc;
}

} // namespace stucanvas::modeling
