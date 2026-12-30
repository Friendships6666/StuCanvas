module;

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <variant>

module stucanvas.modeling;

namespace stucanvas::modeling {

namespace {

std::atomic<std::uint32_t> gNextRenderObjectGeometryId{700000U};

Mat4d makeTranslation(Point3d d) noexcept {
    Mat4d matRowMajor = Mat4d::identity();
    matRowMajor.rows[3] = d.x;
    matRowMajor.rows[7] = d.y;
    matRowMajor.rows[11] = d.z;
    return matRowMajor;
}

Mat4d makeScale(Point3d s) noexcept {
    Mat4d matRowMajor = Mat4d::identity();
    matRowMajor.rows[0] = s.x;
    matRowMajor.rows[5] = s.y;
    matRowMajor.rows[10] = s.z;
    return matRowMajor;
}

Mat4d makeEulerDeg(Point3d eulerDeg) noexcept {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const double rx = eulerDeg.x * kDeg2Rad;
    const double ry = eulerDeg.y * kDeg2Rad;
    const double rz = eulerDeg.z * kDeg2Rad;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);
    Mat4d rotRowMajor = Mat4d::identity();
    rotRowMajor.rows[0] = cy * cz;
    rotRowMajor.rows[1] = sx * sy * cz - cx * sz;
    rotRowMajor.rows[2] = cx * sy * cz + sx * sz;
    rotRowMajor.rows[4] = cy * sz;
    rotRowMajor.rows[5] = sx * sy * sz + cx * cz;
    rotRowMajor.rows[6] = cx * sy * sz - sx * cz;
    rotRowMajor.rows[8] = -sy;
    rotRowMajor.rows[9] = sx * cy;
    rotRowMajor.rows[10] = cx * cy;
    return rotRowMajor;
}

std::optional<stucanvas::art::ArtPayload> extractInlineArt(const ArtBinding& b) {
    if (b.inlineVectorArt.has_value()) return stucanvas::art::ArtPayload{*b.inlineVectorArt};
    if (b.inlineOpenPbr.has_value()) return stucanvas::art::ArtPayload{*b.inlineOpenPbr};
    if (b.inlineAnime.has_value()) return stucanvas::art::ArtPayload{*b.inlineAnime};
    if (b.inlineVolume.has_value()) return stucanvas::art::ArtPayload{*b.inlineVolume};
    return std::nullopt;
}

stucanvas::art::ArtPayload lerpArtPayload(const stucanvas::art::ArtPayload& a,
                                          const stucanvas::art::ArtPayload& b,
                                          float t) {
    using namespace stucanvas::art;
    if (std::holds_alternative<VectorArtNode>(a) && std::holds_alternative<VectorArtNode>(b)) {
        return lerpVectorArt(std::get<VectorArtNode>(a), std::get<VectorArtNode>(b), t);
    }
    if (std::holds_alternative<OpenPbrMaterialNode>(a) && std::holds_alternative<OpenPbrMaterialNode>(b)) {
        return lerpOpenPbrMaterial(std::get<OpenPbrMaterialNode>(a), std::get<OpenPbrMaterialNode>(b), t);
    }
    if (std::holds_alternative<AnimeMaterialNode>(a) && std::holds_alternative<AnimeMaterialNode>(b)) {
        return lerpAnimeMaterial(std::get<AnimeMaterialNode>(a), std::get<AnimeMaterialNode>(b), t);
    }
    if (std::holds_alternative<VolumeMaterialNode>(a) && std::holds_alternative<VolumeMaterialNode>(b)) {
        return lerpVolumeMaterial(std::get<VolumeMaterialNode>(a), std::get<VolumeMaterialNode>(b), t);
    }
    return (t < 0.5f) ? a : b;
}

} // namespace

RenderObject RenderObject::from(Mesh3d mesh) {
    RenderObject obj{};
    obj.binding_ = mesh.art();
    obj.art_ = extractInlineArt(obj.binding_);
    obj.resource_ = std::move(mesh);
    return obj;
}

RenderObject RenderObject::from(Brep3d brep) {
    RenderObject obj{};
    obj.binding_ = brep.art();
    obj.art_ = extractInlineArt(obj.binding_);
    obj.resource_ = std::move(brep);
    return obj;
}

RenderObject RenderObject::from(Volume3d volume) {
    RenderObject obj{};
    obj.binding_ = volume.art();
    obj.art_ = extractInlineArt(obj.binding_);
    obj.resource_ = std::move(volume);
    return obj;
}

RenderObject RenderObject::from(PointCloud3d cloud) {
    RenderObject obj{};
    obj.binding_ = cloud.art();
    obj.art_ = extractInlineArt(obj.binding_);
    obj.resource_ = std::move(cloud);
    return obj;
}

RenderObject RenderObject::from(Polyline3d polyline) {
    RenderObject obj{};
    obj.binding_ = polyline.art();
    obj.art_ = extractInlineArt(obj.binding_);
    obj.resource_ = std::move(polyline);
    return obj;
}

RenderObject RenderObject::from(Vector vector) {
    RenderObject obj{};
    obj.binding_ = vector.art();
    obj.art_ = extractInlineArt(obj.binding_);
    obj.resource_ = std::move(vector);
    return obj;
}

RenderObject RenderObject::make(GeometryResource resource,
                                stucanvas::art::ArtPayload art,
                                Mat4d modelMatrixRowMajor) {
    RenderObject obj{};
    obj.resource_ = std::move(resource);
    obj.art_ = std::move(art);
    obj.modelMatrixRowMajor_ = modelMatrixRowMajor;
    return obj;
}

RenderObject RenderObject::withResource(this RenderObject self, GeometryResource resource) {
    self.resource_ = std::move(resource);
    return self;
}

RenderObject RenderObject::withArt(this RenderObject self, stucanvas::art::ArtPayload art) {
    self.art_ = std::move(art);
    return self;
}

RenderObject RenderObject::withArtId(this RenderObject self, std::uint32_t artId) {
    self.art_.reset();
    // Route tag bits match ArtStore conventions; GraphicsHub also inspects ArtStore::findArt(artId)
    if ((artId & 0x80000000U) != 0U) {
        self.binding_.vectorArtId = artId;
        self.binding_.materialId = 0U;
        self.binding_.customShaderArtId = 0U;
    } else if ((artId & 0x40000000U) != 0U) {
        self.binding_.customShaderArtId = artId;
        self.binding_.vectorArtId = 0U;
        self.binding_.materialId = 0U;
    } else {
        self.binding_.materialId = artId;
        self.binding_.vectorArtId = 0U;
        self.binding_.customShaderArtId = 0U;
    }
    return self;
}

RenderObject RenderObject::withGeometryId(this RenderObject self, std::uint32_t id) {
    self.binding_.geometryId = id;
    return self;
}

RenderObject RenderObject::bindArt(this RenderObject self, stucanvas::art::ArtStore& store, std::uint32_t artId) {
    if (self.binding_.geometryId == 0U) {
        self.binding_.geometryId = gNextRenderObjectGeometryId.fetch_add(1U, std::memory_order_relaxed);
    }
    store.bindMaterialToGeometry(self.binding_.geometryId, artId);
    return std::move(self).withArtId(artId);
}

RenderObject RenderObject::translate(this RenderObject self, Point3d delta) {
    self.modelMatrixRowMajor_ = makeTranslation(delta) * self.modelMatrixRowMajor_;
    return self;
}

RenderObject RenderObject::scale(this RenderObject self, double uniform) {
    return std::move(self).scale(Point3d{uniform, uniform, uniform});
}

RenderObject RenderObject::scale(this RenderObject self, Point3d factors) {
    self.modelMatrixRowMajor_ = makeScale(factors) * self.modelMatrixRowMajor_;
    return self;
}

RenderObject RenderObject::rotate(this RenderObject self, Point3d eulerDeg) {
    self.modelMatrixRowMajor_ = makeEulerDeg(eulerDeg) * self.modelMatrixRowMajor_;
    return self;
}

RenderObject RenderObject::transform(this RenderObject self, const Mat4d& matrixRowMajor) {
    self.modelMatrixRowMajor_ = matrixRowMajor * self.modelMatrixRowMajor_;
    return self;
}

RenderObject RenderObject::animateTransform(this RenderObject self,
                                            double progress,
                                            Point3d deltaPos,
                                            Point3d deltaEulerDeg,
                                            Point3d scaleFactor) {
    const double t = std::clamp(progress, 0.0, 1.0);
    const double s = t * t * (3.0 - 2.0 * t);
    const Mat4d deltaRowMajor = makeTranslation({deltaPos.x * s, deltaPos.y * s, deltaPos.z * s})
                  * makeEulerDeg({deltaEulerDeg.x * s, deltaEulerDeg.y * s, deltaEulerDeg.z * s})
                  * makeScale({
                        1.0 + (scaleFactor.x - 1.0) * s,
                        1.0 + (scaleFactor.y - 1.0) * s,
                        1.0 + (scaleFactor.z - 1.0) * s,
                    });
    self.modelMatrixRowMajor_ = deltaRowMajor * self.modelMatrixRowMajor_;
    return self;
}

RenderObject RenderObject::animateArtTo(this RenderObject self, const stucanvas::art::ArtPayload& target, double progress) {
    const float u = static_cast<float>(std::clamp(progress, 0.0, 1.0));
    if (!self.art_.has_value()) {
        self.art_ = target;
    } else {
        self.art_ = lerpArtPayload(*self.art_, target, u);
    }
    return self;
}

RenderObject RenderObject::fadeIn(this RenderObject self, double progress) {
    const float a = static_cast<float>(std::clamp(progress, 0.0, 1.0));
    if (!self.art_.has_value()) {
        if (std::holds_alternative<Vector>(self.resource_)) {
            self.resource_ = std::get<Vector>(std::move(self.resource_)).fadeIn(progress);
        }
        return self;
    }
    std::visit([a](auto& node) {
        using N = std::decay_t<decltype(node)>;
        if constexpr (std::is_same_v<N, stucanvas::art::VectorArtNode>) {
            node.primaryColor[3] *= a;
            node.secondaryColor[3] *= a;
        } else if constexpr (std::is_same_v<N, stucanvas::art::OpenPbrMaterialNode>) {
            node.opacity *= a;
            node.baseColor[3] *= a;
        } else if constexpr (std::is_same_v<N, stucanvas::art::AnimeMaterialNode>) {
            node.opacity *= a;
        } else if constexpr (std::is_same_v<N, stucanvas::art::VolumeMaterialNode>) {
            node.densityPerMeter *= a;
        }
    }, *self.art_);
    return self;
}

RenderObject RenderObject::fadeOut(this RenderObject self, double progress) {
    return std::move(self).fadeIn(1.0 - std::clamp(progress, 0.0, 1.0));
}

RenderObject RenderObject::growFromCenter(this RenderObject self, double progress) {
    const double t = std::clamp(progress, 0.0, 1.0);
    const double eased = 1.0 - std::pow(1.0 - t, 3.0);
    const double sc = std::max(1e-4, eased);
    return std::move(self).scale(sc).fadeIn(std::min(1.0, t * 2.0));
}

RenderObject RenderObject::pulseEmissive(this RenderObject self, double progress, float minIntensity, float maxIntensity) {
    const double t = std::clamp(progress, 0.0, 1.0);
    const float wave = static_cast<float>(0.5 - 0.5 * std::cos(t * 6.28318530717958647692));
    const float val = minIntensity + (maxIntensity - minIntensity) * wave;
    if (!self.art_.has_value()) {
        if (std::holds_alternative<Vector>(self.resource_)) {
            self.resource_ = std::get<Vector>(std::move(self.resource_)).pulseGlow(progress, minIntensity, maxIntensity);
        }
        return self;
    }
    std::visit([val](auto& node) {
        using N = std::decay_t<decltype(node)>;
        if constexpr (std::is_same_v<N, stucanvas::art::VectorArtNode>) {
            node.emissiveIntensity = val;
            node.glowIntensity = std::max(node.glowIntensity, val);
        } else if constexpr (std::is_same_v<N, stucanvas::art::OpenPbrMaterialNode>) {
            node.emissionLuminance = val;
        } else if constexpr (std::is_same_v<N, stucanvas::art::AnimeMaterialNode>) {
            node.emissionIntensity = val;
        } else if constexpr (std::is_same_v<N, stucanvas::art::VolumeMaterialNode>) {
            node.emissionIntensityScale = val;
        }
    }, *self.art_);
    return self;
}

RenderObject RenderObject::morphTo(this RenderObject self, const RenderObject& target, double progress) {
    const double t = std::clamp(progress, 0.0, 1.0);
    if (std::holds_alternative<Mesh3d>(self.resource_) && std::holds_alternative<Mesh3d>(target.resource_)) {
        self.resource_ = std::get<Mesh3d>(std::move(self.resource_)).morphTo(std::get<Mesh3d>(target.resource_), t);
    } else if (std::holds_alternative<Vector>(self.resource_) && std::holds_alternative<Vector>(target.resource_)) {
        self.resource_ = std::get<Vector>(std::move(self.resource_)).morphTo(std::get<Vector>(target.resource_), t);
    }
    if (self.art_.has_value() && target.art_.has_value()) {
        self.art_ = lerpArtPayload(*self.art_, *target.art_, static_cast<float>(t));
    }
    return self;
}

RenderObject RenderObject::deformWave(this RenderObject self, double progress, double amplitude, double frequency) {
    if (std::holds_alternative<Mesh3d>(self.resource_)) {
        self.resource_ = std::get<Mesh3d>(std::move(self.resource_))
            .waveDeform(amplitude, (frequency > 1e-6) ? (6.28318530717958647692 / frequency) : 1.0, progress * 6.28318530717958647692);
    } else if (std::holds_alternative<Vector>(self.resource_)) {
        self.resource_ = std::get<Vector>(std::move(self.resource_))
            .warpWave(progress, amplitude, frequency);
    }
    return self;
}

// Shared geometryId & .toRenderObject() bridges (backend-agnostic)
Mesh3d Mesh3d::withGeometryId(this Mesh3d self, std::uint32_t id) { self.art_.geometryId = id; return self; }
Brep3d Brep3d::withGeometryId(this Brep3d self, std::uint32_t id) { self.art_.geometryId = id; return self; }
Volume3d Volume3d::withGeometryId(this Volume3d self, std::uint32_t id) { self.art_.geometryId = id; return self; }
PointCloud2d PointCloud2d::withGeometryId(this PointCloud2d self, std::uint32_t id) { self.art_.geometryId = id; return self; }
PointCloud3d PointCloud3d::withGeometryId(this PointCloud3d self, std::uint32_t id) { self.art_.geometryId = id; return self; }
Polyline3d Polyline3d::withGeometryId(this Polyline3d self, std::uint32_t id) { self.art_.geometryId = id; return self; }

RenderObject Mesh3d::toRenderObject() const { return RenderObject::from(*this); }
RenderObject Brep3d::toRenderObject() const { return RenderObject::from(*this); }
RenderObject Volume3d::toRenderObject() const { return RenderObject::from(*this); }
RenderObject PointCloud3d::toRenderObject() const { return RenderObject::from(*this); }
RenderObject Polyline3d::toRenderObject() const { return RenderObject::from(*this); }
RenderObject Vector::toRenderObject() const { return RenderObject::from(*this); }

} // namespace stucanvas::modeling
