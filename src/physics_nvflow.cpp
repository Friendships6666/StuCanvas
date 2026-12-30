#include "physics_solvers.h"

#include <NvFlowLoader.h>
#include <nanovdb/NanoVDB.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>


namespace stucanvas::storm::detail {

// ============================================================================
// NVIDIA Flow 2 Backend
// ============================================================================

namespace {
void nvFlowPrintError(const char* str, void* /*userdata*/) {
    if (str && str[0] != '\0') {
        // Keep stderr clean on expected probe fallback; errors throw std::runtime_error if fatal
    }
}
void nvFlowLogPrint(NvFlowLogLevel /*level*/, const char* /*format*/, ...) {}
} // namespace

struct NvFlowWorldBackend::Impl {
    ScFluidWorld3DConfig cfg{};
    NvFlowLoader loader{};
    NvFlowDeviceManager* deviceManager{nullptr};
    NvFlowDevice* device{nullptr};
    NvFlowDeviceQueue* deviceQueue{nullptr};
    NvFlowContextInterface contextInterface{};
    NvFlowGrid* grid{nullptr};
    NvFlowGridParamsNamed* gridParamsNamed{nullptr};
    bool gpuBackend{false};

    double simTime{0.0};
    double timeError{0.0};
    NvFlowUint64 version{1ULL};

    std::vector<NvFlowGridEmitterSphereParams> sphereEmitters;
    std::vector<NvFlowGridEmitterBoxParams> boxEmitters;

    // Latest NanoVDB readback snapshots (raw NanoVDB bytes)
    struct alignas(32) AlignedChunk32 {
        std::array<std::uint8_t, 32> bytes{};
    };
    struct AlignedBuffer32 {
        std::vector<AlignedChunk32> chunks{};
        std::size_t byteSize{0};
        void assign(const std::uint8_t* src, std::size_t n) {
            byteSize = n;
            chunks.resize((n + 31U) / 32U);
            if (n > 0U && src != nullptr) {
                std::memcpy(chunks.data(), src, n);
            }
        }
        [[nodiscard]] const std::uint8_t* data() const noexcept {
            return chunks.empty() ? nullptr : reinterpret_cast<const std::uint8_t*>(chunks.data());
        }
        [[nodiscard]] std::size_t size() const noexcept { return byteSize; }
    };
    AlignedBuffer32 velocityNanoVdb;
    AlignedBuffer32 smokeNanoVdb;
    AlignedBuffer32 temperatureNanoVdb;
    AlignedBuffer32 burnNanoVdb;
    AlignedBuffer32 fuelNanoVdb;

    // Scratch buffers returned by readbackVoxelGrid()
    mutable std::vector<float> denseSmoke;
    mutable std::vector<float> denseTemperature;
    mutable std::vector<float> denseBurn;
    mutable std::vector<float> denseFuel;

    ~Impl() {
        if (gridParamsNamed && loader.gridParamsInterface.destroyGridParamsNamed) {
            loader.gridParamsInterface.destroyGridParamsNamed(gridParamsNamed);
            gridParamsNamed = nullptr;
        }
        if (grid && deviceQueue && loader.gridInterface.destroyGrid && loader.deviceInterface.getContext) {
            NvFlowContext* ctx = loader.deviceInterface.getContext(deviceQueue);
            loader.gridInterface.destroyGrid(ctx, grid);
            grid = nullptr;
        }
        if (device && deviceManager && loader.deviceInterface.destroyDevice) {
            if (deviceQueue && loader.deviceInterface.waitIdle) {
                loader.deviceInterface.waitIdle(deviceQueue);
            }
            loader.deviceInterface.destroyDevice(deviceManager, device);
            device = nullptr;
        }
        if (deviceManager && loader.deviceInterface.destroyDeviceManager) {
            loader.deviceInterface.destroyDeviceManager(deviceManager);
            deviceManager = nullptr;
        }
        NvFlowLoaderDestroy(&loader);
    }
};

NvFlowWorldBackend::NvFlowWorldBackend(const ScFluidWorld3DConfig& cfg)
    : impl_(new Impl()) {
    std::unique_ptr<Impl> guard(impl_);
    impl_->cfg = cfg;
    const std::string flowLib = std::string(STUCANVAS_NVFLOW_LIB_DIR) + "/libnvflow.so";
    const std::string extLib = std::string(STUCANVAS_NVFLOW_LIB_DIR) + "/libnvflowext.so";

    auto tryInitApi = [&](NvFlowContextApi api) -> bool {
        if (impl_->loader.module_nvflow || impl_->loader.module_nvflowext) {
            NvFlowLoaderDestroy(&impl_->loader);
        }
        std::memset(&impl_->loader, 0, sizeof(impl_->loader));
        NvFlowLoaderInitDeviceAPICustom(
            &impl_->loader,
            nvFlowPrintError,
            nullptr,
            api,
            nullptr,
            flowLib.c_str(),
            nullptr,
            extLib.c_str());
        if (!impl_->loader.module_nvflow || !impl_->loader.module_nvflowext) {
            return false;
        }
        impl_->deviceManager = impl_->loader.deviceInterface.createDeviceManager(NV_FLOW_FALSE, nullptr, 0U);
        if (!impl_->deviceManager) {
            return false;
        }
        NvFlowDeviceDesc devDesc = {};
        devDesc.deviceIndex = 0U;
        devDesc.enableExternalUsage = NV_FLOW_FALSE;
        devDesc.logPrint = nvFlowLogPrint;
        impl_->device = impl_->loader.deviceInterface.createDevice(impl_->deviceManager, &devDesc);
        if (!impl_->device) {
            impl_->loader.deviceInterface.destroyDeviceManager(impl_->deviceManager);
            impl_->deviceManager = nullptr;
            return false;
        }
        impl_->deviceQueue = impl_->loader.deviceInterface.getDeviceQueue(impl_->device);
        if (!impl_->deviceQueue) return false;
        auto* contextInterface = impl_->loader.deviceInterface.getContextInterface(impl_->deviceQueue);
        NvFlowContext* ctx = impl_->loader.deviceInterface.getContext(impl_->deviceQueue);
        if (!contextInterface || !ctx) return false;
        NvFlowContextInterface_duplicate(&impl_->contextInterface, contextInterface);

        NvFlowGridDesc gridDesc = NvFlowGridDesc_default;
        gridDesc.maxLocations = cfg.maxBlocks;
        impl_->grid = impl_->loader.gridInterface.createGrid(
            &impl_->contextInterface,
            ctx,
            impl_->loader.opList_orig,
            impl_->loader.extOpList_orig,
            &gridDesc);
        if (!impl_->grid) return false;
        static std::atomic<std::uint64_t> flowNameSeq{0};
        const std::string uniqueFlowName =
            "stucanvasFlow_" + std::to_string(flowNameSeq.fetch_add(1U, std::memory_order_relaxed));
        impl_->gridParamsNamed = impl_->loader.gridParamsInterface.createGridParamsNamed(uniqueFlowName.c_str());
        if (!impl_->gridParamsNamed) return false;
        impl_->gpuBackend = (api == eNvFlowContextApi_vulkan);
        return true;
    };

    // The pinned Flow CPU backend has no simulation dispatch for this pipeline.
    if (!cfg.preferGpu || !tryInitApi(eNvFlowContextApi_vulkan)) {
        throw std::runtime_error("NvFlowWorldBackend: failed to initialize NVIDIA Flow 2 (Vulkan required)");
    }
    guard.release();
}

NvFlowWorldBackend::~NvFlowWorldBackend() {
    delete impl_;
    impl_ = nullptr;
}

static NvFlowGridEmitterSphereParams makeFlowSphereEmitter(const ScFluidSphereEmitterDesc& d, NvFlowUint64 luid) {
    NvFlowGridEmitterSphereParams p = NvFlowEmitterSphereParams_default;
    p.luid = luid;
    p.enabled = d.enabled ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    p.position = {static_cast<float>(d.position[0]), static_cast<float>(d.position[1]), static_cast<float>(d.position[2])};
    p.radius = static_cast<float>(d.radius);
    p.radiusIsWorldSpace = NV_FLOW_TRUE;
    p.velocity = {static_cast<float>(d.velocity[0]), static_cast<float>(d.velocity[1]), static_cast<float>(d.velocity[2])};
    p.velocityIsWorldSpace = NV_FLOW_TRUE;
    p.temperature = static_cast<float>(d.temperature);
    p.fuel = static_cast<float>(d.fuel);
    p.smoke = static_cast<float>(d.smoke);
    p.coupleRateVelocity = static_cast<float>(d.coupleRateVelocity);
    p.coupleRateTemperature = static_cast<float>(d.coupleRateTemperature);
    p.coupleRateFuel = static_cast<float>(d.coupleRateFuel);
    p.coupleRateSmoke = static_cast<float>(d.coupleRateSmoke);
    return p;
}

static NvFlowGridEmitterBoxParams makeFlowBoxEmitter(const ScFluidBoxEmitterDesc& d, NvFlowUint64 luid) {
    NvFlowGridEmitterBoxParams p = NvFlowEmitterBoxParams_default;
    p.luid = luid;
    p.enabled = d.enabled ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    p.position = {static_cast<float>(d.position[0]), static_cast<float>(d.position[1]), static_cast<float>(d.position[2])};
    p.halfSize = {static_cast<float>(d.halfSize[0]),
                  static_cast<float>(d.halfSize[1]),
                  static_cast<float>(d.halfSize[2])};
    p.velocity = {static_cast<float>(d.velocity[0]), static_cast<float>(d.velocity[1]), static_cast<float>(d.velocity[2])};
    p.velocityIsWorldSpace = NV_FLOW_TRUE;
    p.temperature = static_cast<float>(d.temperature);
    p.fuel = static_cast<float>(d.fuel);
    p.smoke = static_cast<float>(d.smoke);
    p.coupleRateVelocity = static_cast<float>(d.coupleRateVelocity);
    p.coupleRateTemperature = static_cast<float>(d.coupleRateTemperature);
    p.coupleRateFuel = static_cast<float>(d.coupleRateFuel);
    p.coupleRateSmoke = static_cast<float>(d.coupleRateSmoke);
    return p;
}

std::uint32_t NvFlowWorldBackend::addSphereEmitter(const ScFluidSphereEmitterDesc& desc) {
    const std::uint32_t idx = static_cast<std::uint32_t>(impl_->sphereEmitters.size());
    impl_->sphereEmitters.push_back(makeFlowSphereEmitter(desc, 1000ULL + idx));
    return idx;
}

std::uint32_t NvFlowWorldBackend::addBoxEmitter(const ScFluidBoxEmitterDesc& desc) {
    const std::uint32_t idx = static_cast<std::uint32_t>(impl_->boxEmitters.size());
    impl_->boxEmitters.push_back(makeFlowBoxEmitter(desc, 20000ULL + idx));
    return idx;
}

void NvFlowWorldBackend::updateSphereEmitter(std::uint32_t emitterId, const ScFluidSphereEmitterDesc& desc) {
    if (emitterId >= impl_->sphereEmitters.size()) {
        throw std::out_of_range("NvFlowWorldBackend::updateSphereEmitter: invalid emitter id");
    }
    impl_->sphereEmitters[emitterId] = makeFlowSphereEmitter(desc, 1000ULL + emitterId);
}

void NvFlowWorldBackend::updateBoxEmitter(std::uint32_t emitterId, const ScFluidBoxEmitterDesc& desc) {
    if (emitterId >= impl_->boxEmitters.size()) {
        throw std::out_of_range("NvFlowWorldBackend::updateBoxEmitter: invalid emitter id");
    }
    impl_->boxEmitters[emitterId] = makeFlowBoxEmitter(desc, 20000ULL + emitterId);
}

void NvFlowWorldBackend::step(double dt) {
    const float solverDt = static_cast<float>(dt);
    NvFlowGridSimulateLayerParams simParams = NvFlowGridSimulateLayerParams_default;
    simParams.densityCellSize = static_cast<float>(impl_->cfg.cellSizeMeters);
    simParams.advection.combustionEnabled = impl_->cfg.combustionEnabled ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    simParams.advection.buoyancyPerTemp = static_cast<float>(impl_->cfg.buoyancyPerTemp);
    simParams.advection.buoyancyPerSmoke = static_cast<float>(impl_->cfg.buoyancyPerSmoke);
    simParams.advection.coolingRate = static_cast<float>(impl_->cfg.coolingRate);
    simParams.advection.ignitionTemp = static_cast<float>(impl_->cfg.ignitionTemp);
    simParams.advection.burnPerTemp = static_cast<float>(impl_->cfg.burnPerTemp);
    simParams.advection.fuelPerBurn = static_cast<float>(impl_->cfg.fuelPerBurn);
    simParams.advection.tempPerBurn = static_cast<float>(impl_->cfg.tempPerBurn);
    simParams.advection.smokePerBurn = static_cast<float>(impl_->cfg.smokePerBurn);
    simParams.advection.divergencePerBurn = static_cast<float>(impl_->cfg.divergencePerBurn);
    simParams.advection.gravity = {
        static_cast<float>(impl_->cfg.gravityMps2[0]),
        static_cast<float>(impl_->cfg.gravityMps2[1]),
        static_cast<float>(impl_->cfg.gravityMps2[2])};
    simParams.vorticity.enabled = (impl_->cfg.vorticityStrength > 0.0) ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    simParams.vorticity.forceScale = static_cast<float>(impl_->cfg.vorticityStrength);
    simParams.nanoVdbExport.enabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.velocityEnabled = impl_->cfg.readbackVelocity ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    simParams.nanoVdbExport.readbackEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.temperatureEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.fuelEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.burnEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.smokeEnabled = NV_FLOW_TRUE;

    NvFlowGridSimulateLayerParams* pSim = &simParams;
    std::vector<NvFlowGridEmitterSphereParams*> spherePtrs;
    spherePtrs.reserve(impl_->sphereEmitters.size());
    for (auto& s : impl_->sphereEmitters) spherePtrs.push_back(&s);
    std::vector<NvFlowGridEmitterBoxParams*> boxPtrs;
    boxPtrs.reserve(impl_->boxEmitters.size());
    for (auto& b : impl_->boxEmitters) boxPtrs.push_back(&b);

    std::vector<NvFlowDatabaseTypeSnapshot> typeSnapshots;
    typeSnapshots.push_back({impl_->version, &NvFlowGridSimulateLayerParams_NvFlowReflectDataType, reinterpret_cast<NvFlowUint8**>(&pSim), 1ULL});
    if (!spherePtrs.empty()) {
        typeSnapshots.push_back({impl_->version, &NvFlowGridEmitterSphereParams_NvFlowReflectDataType, reinterpret_cast<NvFlowUint8**>(spherePtrs.data()), spherePtrs.size()});
    }
    if (!boxPtrs.empty()) {
        typeSnapshots.push_back({impl_->version, &NvFlowGridEmitterBoxParams_NvFlowReflectDataType, reinterpret_cast<NvFlowUint8**>(boxPtrs.data()), boxPtrs.size()});
    }

    NvFlowDatabaseSnapshot dbSnap{impl_->version, typeSnapshots.data(), typeSnapshots.size()};
    NvFlowGridParamsDescSnapshot commitSnap{dbSnap, impl_->simTime, solverDt, NV_FLOW_FALSE, nullptr, 0ULL};

    NvFlowGridParams* gridParams = impl_->loader.gridParamsInterface.mapGridParamsNamed(impl_->gridParamsNamed);
    if (!gridParams) throw std::runtime_error("Flow: failed to acquire grid parameters");
    impl_->loader.gridParamsInterface.commitParams(gridParams, &commitSnap);

    NvFlowGridParamsDesc gridParamsDesc = {};
    NvFlowGridParamsSnapshot* paramsSnapshot = impl_->loader.gridParamsInterface.getParamsSnapshot(gridParams, impl_->simTime, 0ULL);
    if (paramsSnapshot != nullptr && impl_->loader.gridParamsInterface.mapParamsDesc(gridParams, paramsSnapshot, &gridParamsDesc)) {
        NvFlowContext* ctx = impl_->loader.deviceInterface.getContext(impl_->deviceQueue);
        impl_->loader.gridInterface.simulate(ctx, impl_->grid, &gridParamsDesc, NV_FLOW_FALSE);

        NvFlowGridRenderData renderData = {};
        impl_->loader.gridInterface.getRenderData(ctx, impl_->grid, &renderData);

        NvFlowUint64 flushedFrameId = 0ULL;
        if (impl_->loader.deviceInterface.flush(impl_->deviceQueue, &flushedFrameId, nullptr, nullptr) != 0) {
            impl_->loader.gridParamsInterface.unmapParamsDesc(gridParams, paramsSnapshot);
            throw std::runtime_error("NvFlowWorldBackend::step: device flush failed");
        }
        impl_->loader.deviceInterface.waitForFrame(impl_->deviceQueue, flushedFrameId);

        auto copyReadback = [](const NvFlowUint8* src, NvFlowUint64 sz, Impl::AlignedBuffer32& dst) {
            if (src != nullptr && sz > 0ULL) {
                dst.assign(src, static_cast<std::size_t>(sz));
            }
        };
        if (renderData.nanoVdb.readbacks != nullptr && renderData.nanoVdb.readbackCount > 0ULL) {
            const auto& rb = renderData.nanoVdb.readbacks[renderData.nanoVdb.readbackCount - 1ULL];
            if (impl_->cfg.readbackVelocity)
                copyReadback(rb.velocityNanoVdbReadback, rb.velocityNanoVdbReadbackSize, impl_->velocityNanoVdb);
            copyReadback(rb.smokeNanoVdbReadback, rb.smokeNanoVdbReadbackSize, impl_->smokeNanoVdb);
            copyReadback(rb.temperatureNanoVdbReadback, rb.temperatureNanoVdbReadbackSize, impl_->temperatureNanoVdb);
            copyReadback(rb.burnNanoVdbReadback, rb.burnNanoVdbReadbackSize, impl_->burnNanoVdb);
            copyReadback(rb.fuelNanoVdbReadback, rb.fuelNanoVdbReadbackSize, impl_->fuelNanoVdb);
        }
        impl_->loader.gridParamsInterface.unmapParamsDesc(gridParams, paramsSnapshot);
    } else {
        throw std::runtime_error("Flow: failed to map simulation parameters");
    }
    const double increment = dt - impl_->timeError;
    const double nextTime = impl_->simTime + increment;
    impl_->timeError = (nextTime - impl_->simTime) - increment;
    impl_->simTime = nextTime;
    impl_->version++;
}

std::optional<std::array<double, 3>> NvFlowWorldBackend::sampleVelocityMps(std::array<double, 3> p) const {
    const auto& data = impl_->velocityNanoVdb;
    if (data.size() < sizeof(nanovdb::GridData)) return std::nullopt;
    const auto* grid = reinterpret_cast<const nanovdb::Vec3fGrid*>(data.data());
    if (!grid->isValid() || grid->gridType() != nanovdb::GridType::Vec3f || grid->gridSize() > data.size())
        return std::nullopt;
    const auto index = grid->worldToIndex(nanovdb::Vec3d(p[0], p[1], p[2]));
    nanovdb::Coord coord;
    for (int k = 0; k < 3; ++k) {
        const double cell = std::round(index[k]);
        if (!std::isfinite(cell) || cell < INT32_MIN || cell > INT32_MAX) return std::nullopt;
        coord[static_cast<unsigned>(k)] = static_cast<int>(cell);
    }
    auto accessor = grid->getAccessor();
    if (!accessor.isActive(coord)) return std::nullopt;
    const auto v = accessor.getValue(coord);
    if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2]))
        throw std::runtime_error("Flow: nonfinite velocity");
    return std::array<double, 3>{v[0], v[1], v[2]};
}

ScFluidVoxelGrid NvFlowWorldBackend::readbackVoxelGrid(std::uint32_t maxDim) const {
    ScFluidVoxelGrid out{};
    out.cellSizeMeters = impl_->cfg.cellSizeMeters;
    out.activeBlockCount = activeBlockCount();

    auto asGrid = [](const Impl::AlignedBuffer32& bytes) -> const nanovdb::FloatGrid* {
        if (bytes.size() < sizeof(nanovdb::GridData)) return nullptr;
        const auto* g = reinterpret_cast<const nanovdb::FloatGrid*>(bytes.data());
        if (!g->isValid() || g->gridType() != nanovdb::GridType::Float || g->gridSize() > bytes.size())
            throw std::runtime_error("Flow: invalid scalar grid snapshot");
        return g;
    };
    const nanovdb::FloatGrid* gSmoke = asGrid(impl_->smokeNanoVdb);
    const nanovdb::FloatGrid* gTemp = asGrid(impl_->temperatureNanoVdb);
    const nanovdb::FloatGrid* gBurn = asGrid(impl_->burnNanoVdb);
    const nanovdb::FloatGrid* gFuel = asGrid(impl_->fuelNanoVdb);

    bool hasBounds = false;
    nanovdb::Vec3d bMin(0.0), bMax(0.0);
    auto accumBounds = [&](const nanovdb::FloatGrid* g) {
        if (!g) return;
        const auto wb = g->worldBBox();
        if (wb.empty()) return;
        for (int k = 0; k < 3; ++k)
            if (!std::isfinite(wb.min()[k]) || !std::isfinite(wb.max()[k]))
                throw std::runtime_error("Flow: nonfinite grid bounds");
        if (!hasBounds) {
            bMin = wb.min();
            bMax = wb.max();
            hasBounds = true;
        } else {
            for (int k = 0; k < 3; ++k) {
                bMin[k] = std::min(bMin[k], wb.min()[k]);
                bMax[k] = std::max(bMax[k], wb.max()[k]);
            }
        }
    };
    accumBounds(gSmoke);
    accumBounds(gTemp);
    accumBounds(gBurn);
    accumBounds(gFuel);

    if (!hasBounds) {
        return out;
    }

    const double cs = impl_->cfg.cellSizeMeters;
    const double spanX = std::max(cs, bMax[0] - bMin[0]);
    const double spanY = std::max(cs, bMax[1] - bMin[1]);
    const double spanZ = std::max(cs, bMax[2] - bMin[2]);
    if (!(std::max({spanX, spanY, spanZ}) / cs <= UINT32_MAX))
        throw std::runtime_error("Flow: grid extent out of range");
    std::uint32_t nx = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::ceil(spanX / cs)));
    std::uint32_t ny = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::ceil(spanY / cs)));
    std::uint32_t nz = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::ceil(spanZ / cs)));

    const std::uint32_t readbackLimit = maxDim;
    const std::uint32_t peak = std::max({nx, ny, nz});
    if (peak > readbackLimit) {
        const double s = static_cast<double>(readbackLimit) / static_cast<double>(peak);
        nx = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::round(nx * s)));
        ny = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::round(ny * s)));
        nz = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::round(nz * s)));
    }

    const std::size_t total = static_cast<std::size_t>(nx) * ny * nz;
    impl_->denseSmoke.assign(total, 0.0f);
    impl_->denseTemperature.assign(total, 0.0f);
    impl_->denseBurn.assign(total, 0.0f);
    impl_->denseFuel.assign(total, 0.0f);

    auto sampleChannel = [&](const nanovdb::FloatGrid* g, std::vector<float>& dst) {
        if (!g) return;
        auto acc = g->getAccessor();
        for (std::uint32_t z = 0; z < nz; ++z) {
            const double wz = bMin[2] + (static_cast<double>(z) + 0.5) * spanZ / nz;
            for (std::uint32_t y = 0; y < ny; ++y) {
                const double wy = bMin[1] + (static_cast<double>(y) + 0.5) * spanY / ny;
                for (std::uint32_t x = 0; x < nx; ++x) {
                    const double wx = bMin[0] + (static_cast<double>(x) + 0.5) * spanX / nx;
                    const nanovdb::Vec3d idxPos = g->worldToIndex(nanovdb::Vec3d(wx, wy, wz));
                    for (int k = 0; k < 3; ++k)
                        if (!(idxPos[k] >= INT32_MIN && idxPos[k] < INT32_MAX))
                            throw std::runtime_error("Flow: invalid sampling coordinate");
                    const int ix = static_cast<int>(std::floor(idxPos[0]));
                    const int iy = static_cast<int>(std::floor(idxPos[1]));
                    const int iz = static_cast<int>(std::floor(idxPos[2]));
                    const float fx = static_cast<float>(idxPos[0] - ix);
                    const float fy = static_cast<float>(idxPos[1] - iy);
                    const float fz = static_cast<float>(idxPos[2] - iz);
                    auto gv = [&](int dx, int dy, int dz) {
                        const auto v = acc.getValue(nanovdb::Coord(ix + dx, iy + dy, iz + dz));
                        if (!std::isfinite(v)) throw std::runtime_error("Flow: nonfinite voxel");
                        return g == gTemp ? v : std::max(0.0f, v);
                    };
                    const float c00 = gv(0, 0, 0) * (1.0f - fx) + gv(1, 0, 0) * fx;
                    const float c10 = gv(0, 1, 0) * (1.0f - fx) + gv(1, 1, 0) * fx;
                    const float c01 = gv(0, 0, 1) * (1.0f - fx) + gv(1, 0, 1) * fx;
                    const float c11 = gv(0, 1, 1) * (1.0f - fx) + gv(1, 1, 1) * fx;
                    const float c0 = c00 * (1.0f - fy) + c10 * fy;
                    const float c1 = c01 * (1.0f - fy) + c11 * fy;
                    const std::size_t flat = (static_cast<std::size_t>(z) * ny + y) * nx + x;
                    dst[flat] = c0 * (1.0f - fz) + c1 * fz;
                }
            }
        }
    };

    sampleChannel(gSmoke, impl_->denseSmoke);
    sampleChannel(gTemp, impl_->denseTemperature);
    sampleChannel(gBurn, impl_->denseBurn);
    sampleChannel(gFuel, impl_->denseFuel);

    out.width = nx;
    out.height = ny;
    out.depth = nz;
    for (int k = 0; k < 3; ++k) {
        out.boundsMin[k] = bMin[k];
        out.boundsMax[k] = bMax[k];
    }
    out.voxelCount = total;
    out.smoke = impl_->denseSmoke.data();
    out.temperature = impl_->denseTemperature.data();
    out.burn = impl_->denseBurn.data();
    out.fuel = impl_->denseFuel.data();
    return out;
}

std::uint32_t NvFlowWorldBackend::activeBlockCount() const noexcept {
    if (!impl_ || !impl_->grid || !impl_->loader.gridInterface.getActiveBlockCount) {
        return 0U;
    }
    return impl_->loader.gridInterface.getActiveBlockCount(impl_->grid);
}

bool NvFlowWorldBackend::usingGpuBackend() const noexcept {
    return impl_ != nullptr && impl_->gpuBackend;
}

} // namespace stucanvas::storm::detail
