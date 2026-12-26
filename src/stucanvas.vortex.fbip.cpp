module;

#include <atomic>
#include <cstdint>

module stucanvas.modeling;

namespace stucanvas::modeling {

namespace {

std::atomic<std::uint32_t> gNextVortexGeometryId{200000U};

std::uint32_t ensureVortexGeometryId(ArtBinding& binding) noexcept {
    if (binding.geometryId == 0U) {
        binding.geometryId = gNextVortexGeometryId.fetch_add(1U, std::memory_order_relaxed);
    }
    return binding.geometryId;
}

} // namespace

// ============================================================================
// Vortex Render Backend: Bidirectional Art Binding & Inline FBIP Materials
// (OpenPbrMaterialNode / AnimeMaterialNode / VolumeMaterialNode)
// ============================================================================

Mesh3d Mesh3d::bindMaterial(this Mesh3d self, stucanvas::art::ArtStore& store, std::uint32_t materialId) {
    const std::uint32_t gid = ensureVortexGeometryId(self.art_);
    self.art_.materialId = materialId;
    self.art_.inlineOpenPbr.reset();
    self.art_.inlineAnime.reset();
    store.bindMaterialToGeometry(gid, materialId);
    return self;
}

Mesh3d Mesh3d::withMaterial(this Mesh3d self, std::uint32_t materialId) {
    self.art_.materialId = materialId;
    return self;
}

Mesh3d Mesh3d::withOpenPbr(this Mesh3d self, const stucanvas::art::OpenPbrMaterialNode& material) {
    self.art_.inlineOpenPbr = material;
    self.art_.inlineAnime.reset();
    return self;
}

Mesh3d Mesh3d::withAnimeMaterial(this Mesh3d self, const stucanvas::art::AnimeMaterialNode& material) {
    self.art_.inlineAnime = material;
    self.art_.inlineOpenPbr.reset();
    return self;
}

Brep3d Brep3d::bindMaterial(this Brep3d self, stucanvas::art::ArtStore& store, std::uint32_t materialId) {
    const std::uint32_t gid = ensureVortexGeometryId(self.art_);
    self.art_.materialId = materialId;
    self.art_.inlineOpenPbr.reset();
    self.art_.inlineAnime.reset();
    store.bindMaterialToGeometry(gid, materialId);
    return self;
}

Brep3d Brep3d::withMaterial(this Brep3d self, std::uint32_t materialId) {
    self.art_.materialId = materialId;
    return self;
}

Brep3d Brep3d::withOpenPbr(this Brep3d self, const stucanvas::art::OpenPbrMaterialNode& material) {
    self.art_.inlineOpenPbr = material;
    self.art_.inlineAnime.reset();
    return self;
}

Brep3d Brep3d::withAnimeMaterial(this Brep3d self, const stucanvas::art::AnimeMaterialNode& material) {
    self.art_.inlineAnime = material;
    self.art_.inlineOpenPbr.reset();
    return self;
}

Volume3d Volume3d::bindMaterial(this Volume3d self, stucanvas::art::ArtStore& store, std::uint32_t materialId) {
    const std::uint32_t gid = ensureVortexGeometryId(self.art_);
    self.art_.materialId = materialId;
    self.art_.inlineVolume.reset();
    store.bindMaterialToGeometry(gid, materialId);
    return self;
}

Volume3d Volume3d::withMaterial(this Volume3d self, std::uint32_t materialId) {
    self.art_.materialId = materialId;
    return self;
}

Volume3d Volume3d::withVolumeMaterial(this Volume3d self, const stucanvas::art::VolumeMaterialNode& material) {
    self.art_.inlineVolume = material;
    return self;
}

} // namespace stucanvas::modeling
