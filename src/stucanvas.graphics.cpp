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

#include "detail_reflect_hash.h"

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

constexpr const char* kValidationLayerName = "VK_LAYER_KHRONOS_validation";

VKAPI_ATTR VkBool32 VKAPI_CALL debugMessengerCallback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT /*types*/,
    const VkDebugUtilsMessengerCallbackDataEXT* /*callbackData*/,
    void* userData) {
    if ((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) != 0 && userData != nullptr) {
        auto* counter = static_cast<std::atomic<std::uint64_t>*>(userData);
        counter->fetch_add(1, std::memory_order_relaxed);
    }
    return VK_FALSE;
}

class SkiaVmaAllocator final : public skgpu::VulkanMemoryAllocator {
public:
    explicit SkiaVmaAllocator(void* allocator) noexcept : allocator_(allocator) {}

    VkResult allocateImageMemory(VkImage image,
                                 uint32_t allocationPropertyFlags,
                                 skgpu::VulkanBackendMemory* memory) override {
        const bool dedicated = (allocationPropertyFlags & kDedicatedAllocation_AllocationPropertyFlag) != 0;
        const bool lazy = (allocationPropertyFlags & kLazyAllocation_AllocationPropertyFlag) != 0;
        void* allocation = nullptr;
        const VkResult res = detail::vma::allocateMemoryForImage(allocator_, image, dedicated, lazy, &allocation);
        if (res == VK_SUCCESS) {
            *memory = reinterpret_cast<skgpu::VulkanBackendMemory>(allocation);
        }
        return res;
    }

    VkResult allocateBufferMemory(VkBuffer buffer,
                                  BufferUsage usage,
                                  uint32_t allocationPropertyFlags,
                                  skgpu::VulkanBackendMemory* memory) override {
        detail::vma::BufferAllocKind kind = detail::vma::BufferAllocKind::GpuOnly;
        switch (usage) {
            case BufferUsage::kGpuOnly:
                kind = detail::vma::BufferAllocKind::GpuOnly;
                break;
            case BufferUsage::kCpuWritesGpuReads:
                kind = detail::vma::BufferAllocKind::CpuWritesGpuReads;
                break;
            case BufferUsage::kTransfersFromCpuToGpu:
                kind = detail::vma::BufferAllocKind::TransfersFromCpuToGpu;
                break;
            case BufferUsage::kTransfersFromGpuToCpu:
                kind = detail::vma::BufferAllocKind::TransfersFromGpuToCpu;
                break;
        }
        const bool dedicated = (allocationPropertyFlags & kDedicatedAllocation_AllocationPropertyFlag) != 0;
        const bool mapped = (allocationPropertyFlags & kPersistentlyMapped_AllocationPropertyFlag) != 0;
        void* allocation = nullptr;
        const VkResult res = detail::vma::allocateMemoryForBuffer(
            allocator_, buffer, kind, dedicated, mapped, &allocation);
        if (res == VK_SUCCESS) {
            *memory = reinterpret_cast<skgpu::VulkanBackendMemory>(allocation);
        }
        return res;
    }

    void getAllocInfo(const skgpu::VulkanBackendMemory& memory, skgpu::VulkanAlloc* allocInfo) const override {
        void* allocation = reinterpret_cast<void*>(memory);
        VkDeviceMemory devMem = VK_NULL_HANDLE;
        VkDeviceSize offset = 0;
        VkDeviceSize size = 0;
        VkMemoryPropertyFlags memFlags = 0;
        detail::vma::getAllocationInfo(allocator_, allocation, &devMem, &offset, &size, &memFlags);

        allocInfo->fMemory = devMem;
        allocInfo->fOffset = offset;
        allocInfo->fSize = size;
        allocInfo->fBackendMemory = memory;
        allocInfo->fFlags = 0;
        if ((memFlags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0) {
            allocInfo->fFlags |= skgpu::VulkanAlloc::kMappable_Flag;
        }
        if ((memFlags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) == 0) {
            allocInfo->fFlags |= skgpu::VulkanAlloc::kNoncoherent_Flag;
        }
        if ((memFlags & VK_MEMORY_PROPERTY_LAZILY_ALLOCATED_BIT) != 0) {
            allocInfo->fFlags |= skgpu::VulkanAlloc::kLazilyAllocated_Flag;
        }
    }

    VkResult mapMemory(const skgpu::VulkanBackendMemory& memory, void** data) override {
        return detail::vma::mapMemory(allocator_, reinterpret_cast<void*>(memory), data);
    }

    void unmapMemory(const skgpu::VulkanBackendMemory& memory) override {
        detail::vma::unmapMemory(allocator_, reinterpret_cast<void*>(memory));
    }

    VkResult flushMemory(const skgpu::VulkanBackendMemory& memory,
                         VkDeviceSize offset,
                         VkDeviceSize size) override {
        return detail::vma::flushAllocation(allocator_, reinterpret_cast<void*>(memory), offset, size);
    }

    VkResult invalidateMemory(const skgpu::VulkanBackendMemory& memory,
                              VkDeviceSize offset,
                              VkDeviceSize size) override {
        return detail::vma::invalidateAllocation(allocator_, reinterpret_cast<void*>(memory), offset, size);
    }

    void freeMemory(const skgpu::VulkanBackendMemory& memory) override {
        detail::vma::freeMemory(allocator_, reinterpret_cast<void*>(memory));
    }

    std::pair<uint64_t, uint64_t> totalAllocatedAndUsedMemory() const override {
        std::uint64_t blockBytes = 0;
        std::uint64_t allocBytes = 0;
        std::uint64_t allocCount = 0;
        detail::vma::calculateStatistics(allocator_, &blockBytes, &allocBytes, &allocCount);
        return {blockBytes, allocBytes};
    }

private:
    void* allocator_{nullptr};
};


} // namespace

    std::shared_ptr<int> GraphicsHub::Impl::wrapFd(int fd) {
        return std::shared_ptr<int>(new int(fd), [](int* p) noexcept {
            if (p != nullptr) {
                if (*p >= 0) {
                    ::close(*p);
                }
                delete p;
            }
        });
    }

    void GraphicsHub::Impl::sweepVortexCacheEpochGC() {
        const std::uint64_t epoch = vortexCacheEpoch;
        auto sweepMap = [epoch](auto& cache) {
            for (auto it = cache.begin(); it != cache.end();) {
                if (epoch > it->second.lastUsedEpoch &&
                    (epoch - it->second.lastUsedEpoch) > kVortexCacheGcHorizon) {
                    it = cache.erase(it);
                } else {
                    ++it;
                }
            }
        };
        sweepMap(vortexMeshCache);
        sweepMap(vortexVolumeCache);
        sweepMap(vortexBrepTessCache);
    }

    std::filesystem::path GraphicsHub::Impl::getShaderCacheDirPath() const {
        return cacheDirStr.empty()
            ? (std::filesystem::temp_directory_path() / "stucanvas_shaders")
            : std::filesystem::path(cacheDirStr);
    }

    std::filesystem::path GraphicsHub::Impl::makeShaderBinCachePath(std::string_view prefix, std::uint64_t hash) const {
        char hexBuf[32];
        std::snprintf(hexBuf, sizeof(hexBuf), "%016llx", static_cast<unsigned long long>(hash));
        return getShaderCacheDirPath() / (std::string(prefix) + "_" + hexBuf + ".bin");
    }

    bool GraphicsHub::Impl::isShaderBinHeaderValid(const ShaderBinCacheHeader& hdr, std::uint64_t expectedHash, bool expectPair) const noexcept {
        if (hdr.magic != 0x5343424EU || hdr.headerVersion != 2U) {
            return false;
        }
        if (hdr.vendorId != gpuVendorId || hdr.deviceId != gpuDeviceId ||
            hdr.driverVersion != gpuDriverVersion || hdr.shaderBinaryVersion != gpuShaderBinaryVersion) {
            return false;
        }
        if (std::memcmp(hdr.pipelineCacheUuid, gpuPipelineCacheUuid.data(), VK_UUID_SIZE) != 0 ||
            std::memcmp(hdr.shaderBinaryUuid, gpuShaderBinaryUuid.data(), VK_UUID_SIZE) != 0) {
            return false;
        }
        if (hdr.hash != expectedHash) {
            return false;
        }
        constexpr std::uint64_t kMaxBinBytes = 64ULL * 1024ULL * 1024ULL;
        if (hdr.vertBinarySize == 0 || hdr.vertBinarySize >= kMaxBinBytes) {
            return false;
        }
        if (expectPair) {
            if (hdr.fragBinarySize == 0 || hdr.fragBinarySize >= kMaxBinBytes) {
                return false;
            }
        } else if (hdr.fragBinarySize != 0) {
            return false;
        }
        return true;
    }

    GraphicsHub::Impl::ShaderBinCacheHeader GraphicsHub::Impl::makeShaderBinHeader(std::uint64_t hash, std::uint64_t vertSize, std::uint64_t fragSize) const noexcept {
        ShaderBinCacheHeader hdr{};
        hdr.vendorId = gpuVendorId;
        hdr.deviceId = gpuDeviceId;
        hdr.driverVersion = gpuDriverVersion;
        hdr.shaderBinaryVersion = gpuShaderBinaryVersion;
        std::memcpy(hdr.pipelineCacheUuid, gpuPipelineCacheUuid.data(), VK_UUID_SIZE);
        std::memcpy(hdr.shaderBinaryUuid, gpuShaderBinaryUuid.data(), VK_UUID_SIZE);
        hdr.hash = hash;
        hdr.vertBinarySize = vertSize;
        hdr.fragBinarySize = fragSize;
        return hdr;
    }

    bool GraphicsHub::Impl::tryLoadLinkedShaderPairFromBin(const std::filesystem::path& binPath,
                                        std::uint64_t expectedHash,
                                        const VkPushConstantRange& pcRange,
                                        CustomShaderPair& outPair) {
        if (!enableShaderCache || !std::filesystem::exists(binPath)) {
            return false;
        }
        std::ifstream in(binPath, std::ios::binary);
        ShaderBinCacheHeader hdr{};
        if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) ||
            !isShaderBinHeaderValid(hdr, expectedHash, true)) {
            return false;
        }
        std::vector<std::uint8_t> vBin(static_cast<std::size_t>(hdr.vertBinarySize));
        std::vector<std::uint8_t> fBin(static_cast<std::size_t>(hdr.fragBinarySize));
        if (!in.read(reinterpret_cast<char*>(vBin.data()), static_cast<std::streamsize>(hdr.vertBinarySize)) ||
            !in.read(reinterpret_cast<char*>(fBin.data()), static_cast<std::streamsize>(hdr.fragBinarySize))) {
            return false;
        }
        VkShaderCreateInfoEXT infos[2]{};
        infos[0].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        infos[0].nextStage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[0].codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
        infos[0].codeSize = vBin.size();
        infos[0].pCode = vBin.data();
        infos[0].pName = "main";
        infos[0].pushConstantRangeCount = 1;
        infos[0].pPushConstantRanges = &pcRange;

        infos[1].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[1].nextStage = 0;
        infos[1].codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
        infos[1].codeSize = fBin.size();
        infos[1].pCode = fBin.data();
        infos[1].pName = "main";
        infos[1].pushConstantRangeCount = 1;
        infos[1].pPushConstantRanges = &pcRange;

        VkShaderEXT created[2]{VK_NULL_HANDLE, VK_NULL_HANDLE};
        if (pfnCreateShaders(device, 2, infos, nullptr, created) != VK_SUCCESS) {
            return false;
        }
        outPair.vert = created[0];
        outPair.frag = created[1];
        return true;
    }

    void GraphicsHub::Impl::saveLinkedShaderPairToBin(const std::filesystem::path& binPath,
                                   std::uint64_t sourceHash,
                                   const CustomShaderPair& pair) {
        if (!enableShaderCache || pfnGetShaderBinaryData == nullptr ||
            pair.vert == VK_NULL_HANDLE || pair.frag == VK_NULL_HANDLE) {
            return;
        }
        std::size_t vSize = 0;
        std::size_t fSize = 0;
        if (pfnGetShaderBinaryData(device, pair.vert, &vSize, nullptr) != VK_SUCCESS || vSize == 0 ||
            pfnGetShaderBinaryData(device, pair.frag, &fSize, nullptr) != VK_SUCCESS || fSize == 0) {
            return;
        }
        std::vector<std::uint8_t> vBin(vSize);
        std::vector<std::uint8_t> fBin(fSize);
        if (pfnGetShaderBinaryData(device, pair.vert, &vSize, vBin.data()) != VK_SUCCESS ||
            pfnGetShaderBinaryData(device, pair.frag, &fSize, fBin.data()) != VK_SUCCESS) {
            return;
        }
        std::error_code ec;
        std::filesystem::create_directories(binPath.parent_path(), ec);
        std::ofstream out(binPath, std::ios::binary | std::ios::trunc);
        if (!out) {
            return;
        }
        const ShaderBinCacheHeader hdr = makeShaderBinHeader(sourceHash, vSize, fSize);
        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        out.write(reinterpret_cast<const char*>(vBin.data()), static_cast<std::streamsize>(vSize));
        out.write(reinterpret_cast<const char*>(fBin.data()), static_cast<std::streamsize>(fSize));
    }

    GraphicsHub::Impl::CustomShaderPair GraphicsHub::Impl::createLinkedShaderPairFromSpirv(const void* vCode, std::size_t vSize,
                                                     const void* fCode, std::size_t fSize,
                                                     const VkPushConstantRange& pcRange,
                                                     const char* errorTag) {
        VkShaderCreateInfoEXT infos[2]{};
        infos[0].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[0].flags = VK_SHADER_CREATE_LINK_STAGE_BIT_EXT;
        infos[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        infos[0].nextStage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[0].codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        infos[0].codeSize = vSize;
        infos[0].pCode = vCode;
        infos[0].pName = "main";
        infos[0].pushConstantRangeCount = 1;
        infos[0].pPushConstantRanges = &pcRange;

        infos[1].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[1].flags = VK_SHADER_CREATE_LINK_STAGE_BIT_EXT;
        infos[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[1].nextStage = 0;
        infos[1].codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        infos[1].codeSize = fSize;
        infos[1].pCode = fCode;
        infos[1].pName = "main";
        infos[1].pushConstantRangeCount = 1;
        infos[1].pPushConstantRanges = &pcRange;

        VkShaderEXT created[2]{VK_NULL_HANDLE, VK_NULL_HANDLE};
        if (pfnCreateShaders(device, 2, infos, nullptr, created) != VK_SUCCESS) {
            throw std::runtime_error(errorTag);
        }
        return CustomShaderPair{created[0], created[1]};
    }

    VkShaderEXT GraphicsHub::Impl::createOrLoadComputeShader(std::string_view cachePrefix,
                                          const void* spirvCode, std::size_t spirvSize,
                                          VkDescriptorSetLayout descLayout,
                                          const VkPushConstantRange& pcRange,
                                          const char* errorTag) {
        stucanvas::reflect::ReflectHasher spirvHasher;
        spirvHasher.bytes(spirvCode, spirvSize);
        const std::uint64_t spirvHash = spirvHasher.finish64();
        const std::filesystem::path cachePath = makeShaderBinCachePath(cachePrefix, spirvHash);

        if (enableShaderCache && std::filesystem::exists(cachePath)) {
            std::ifstream in(cachePath, std::ios::binary);
            ShaderBinCacheHeader hdr{};
            if (in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) &&
                isShaderBinHeaderValid(hdr, spirvHash, false)) {
                std::vector<std::uint8_t> binData(static_cast<std::size_t>(hdr.vertBinarySize));
                if (in.read(reinterpret_cast<char*>(binData.data()), static_cast<std::streamsize>(hdr.vertBinarySize))) {
                    VkShaderCreateInfoEXT binInfo{};
                    binInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
                    binInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
                    binInfo.codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
                    binInfo.codeSize = binData.size();
                    binInfo.pCode = binData.data();
                    binInfo.pName = "main";
                    binInfo.setLayoutCount = descLayout == VK_NULL_HANDLE ? 0U : 1U;
                    binInfo.pSetLayouts = descLayout == VK_NULL_HANDLE ? nullptr : &descLayout;
                    binInfo.pushConstantRangeCount = 1;
                    binInfo.pPushConstantRanges = &pcRange;
                    VkShaderEXT loaded{VK_NULL_HANDLE};
                    if (pfnCreateShaders(device, 1, &binInfo, nullptr, &loaded) == VK_SUCCESS) {
                        return loaded;
                    }
                }
            }
        }

        VkShaderCreateInfoEXT spvInfo{};
        spvInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        spvInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        spvInfo.codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        spvInfo.codeSize = spirvSize;
        spvInfo.pCode = spirvCode;
        spvInfo.pName = "main";
        spvInfo.setLayoutCount = descLayout == VK_NULL_HANDLE ? 0U : 1U;
        spvInfo.pSetLayouts = descLayout == VK_NULL_HANDLE ? nullptr : &descLayout;
        spvInfo.pushConstantRangeCount = 1;
        spvInfo.pPushConstantRanges = &pcRange;
        VkShaderEXT created{VK_NULL_HANDLE};
        if (pfnCreateShaders(device, 1, &spvInfo, nullptr, &created) != VK_SUCCESS) {
            throw std::runtime_error(errorTag);
        }

        if (enableShaderCache && pfnGetShaderBinaryData != nullptr) {
            std::size_t binSize = 0;
            if (pfnGetShaderBinaryData(device, created, &binSize, nullptr) == VK_SUCCESS && binSize > 0) {
                std::vector<std::uint8_t> binData(binSize);
                if (pfnGetShaderBinaryData(device, created, &binSize, binData.data()) == VK_SUCCESS) {
                    std::error_code ec;
                    std::filesystem::create_directories(cachePath.parent_path(), ec);
                    std::ofstream out(cachePath, std::ios::binary | std::ios::trunc);
                    if (out) {
                        const ShaderBinCacheHeader hdr = makeShaderBinHeader(spirvHash, binSize, 0);
                        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
                        out.write(reinterpret_cast<const char*>(binData.data()),
                                  static_cast<std::streamsize>(binSize));
                    }
                }
            }
        }
        return created;
    }

    GraphicsHub::Impl::CustomShaderPair GraphicsHub::Impl::getOrCompileCustomSlangShader(const stucanvas::art::CustomShaderArtNode& customArt) {
        if (!shaderObjectEnabled || pfnCreateShaders == nullptr || device == VK_NULL_HANDLE) {
            throw std::runtime_error("GraphicsHub: Vector VK_EXT_shader_object not active for CustomShaderArtNode");
        }
        if (customArt.slangSource.empty()) {
            throw std::invalid_argument("CustomShaderArtNode: slangSource must not be empty");
        }

        std::string expandedSource;
        if (customArt.fullModule) {
            expandedSource = customArt.slangSource;
        } else {
            expandedSource = R"SLANG(
struct MeshVertex {
    float3 pos;
    float  _pad0;
    float3 normal;
    float  _pad1;
    float2 uv;
    float2 _pad2;
    float4 color;
};

struct VectorLightGpu {
    float3 posOrDir;
    float  kind;
    float3 color;
    float  intensity;
    float  range;
    float  _pad0;
    float  _pad1;
    float  _pad2;
};

struct CustomPushConstants {
    float4x4 vp;
    float4   primaryColor;
    float4   secondaryColor;
    float4   params0;
    float4   params1;
    float3   camPos;
    float    timeSec;
    float3   ambientColorLinearRgb;
    uint     lightCount;
    MeshVertex*     vertices;
    uint*           indices;
    VectorLightGpu* lights;
    uint            _pad0;
    uint            _pad1;
};

[[vk::push_constant]]
CustomPushConstants pc;

struct CustomFragIn {
    float4 pos : SV_Position;
    float3 worldPos : TEXCOORD0;
    float3 worldNormal : TEXCOORD1;
    float2 uv : TEXCOORD2;
    float4 vertColor : TEXCOORD3;
};

[shader("vertex")]
CustomFragIn vertexMain(uint vId : SV_VertexID) {
    CustomFragIn outVert;
    uint idx = pc.indices[vId];
    MeshVertex v = pc.vertices[idx];
    outVert.pos = mul(pc.vp, float4(v.pos, 1.0));
    outVert.worldPos = v.pos;
    outVert.worldNormal = v.normal;
    outVert.uv = v.uv;
    outVert.vertColor = v.color;
    return outVert;
}
)SLANG";
            expandedSource += "\n";
            expandedSource += customArt.slangSource;
            expandedSource += R"SLANG(

[shader("fragment")]
float4 fragmentMain(CustomFragIn input) : SV_Target {
    return shadeCustom(input);
}
)SLANG";
        }

        // XXH3 64-bit hash for memory + disk SPIR-V / driver binary cache
        stucanvas::reflect::ReflectHasher shaderHasher;
        shaderHasher.add(customArt.fullModule);
        shaderHasher.add(expandedSource);
        const std::uint64_t h = shaderHasher.finish64();

        if (auto it = customShaderCache.find(h); it != customShaderCache.end()) {
            return it->second;
        }

        const VkPushConstantRange pcRange{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, 256};
        const std::filesystem::path cacheBase = getShaderCacheDirPath();
        std::filesystem::create_directories(cacheBase);

        const std::filesystem::path binPath = makeShaderBinCachePath("custom", h);
        CustomShaderPair binPair{};
        if (tryLoadLinkedShaderPairFromBin(binPath, h, pcRange, binPair)) {
            customShaderCache.emplace(h, binPair);
            return binPair;
        }

        char hexBuf[32];
        std::snprintf(hexBuf, sizeof(hexBuf), "%016llx", static_cast<unsigned long long>(h));
        const std::filesystem::path srcPath = cacheBase / (std::string("custom_") + hexBuf + ".slang");
        const std::filesystem::path vertSpvPath = cacheBase / (std::string("custom_") + hexBuf + "_vert.spv");
        const std::filesystem::path fragSpvPath = cacheBase / (std::string("custom_") + hexBuf + "_frag.spv");

        auto readBinary = [](const std::filesystem::path& p) -> std::vector<std::uint8_t> {
            std::ifstream ifs(p, std::ios::binary | std::ios::ate);
            if (!ifs.is_open()) return {};
            const auto sz = ifs.tellg();
            if (sz <= 0) return {};
            std::vector<std::uint8_t> buf(static_cast<std::size_t>(sz));
            ifs.seekg(0);
            ifs.read(reinterpret_cast<char*>(buf.data()), sz);
            return buf;
        };

        std::vector<std::uint8_t> vertSpv = readBinary(vertSpvPath);
        std::vector<std::uint8_t> fragSpv = readBinary(fragSpvPath);

        if (vertSpv.empty() || fragSpv.empty()) {
            {
                std::ofstream ofs(srcPath, std::ios::binary | std::ios::trunc);
                ofs.write(expandedSource.data(), static_cast<std::streamsize>(expandedSource.size()));
            }

            std::filesystem::path slangcPath = std::filesystem::current_path() / "third_party/slang/bin/slangc";
#ifdef STUCANVAS_SOURCE_DIR
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = std::filesystem::path(STUCANVAS_SOURCE_DIR) / "third_party/slang/bin/slangc";
            }
#endif
            if (!std::filesystem::exists(slangcPath)) {
                char exeBuf[4096]{};
                const ssize_t exeLen = ::readlink("/proc/self/exe", exeBuf, sizeof(exeBuf) - 1U);
                if (exeLen > 0) {
                    const auto exeDir = std::filesystem::path(std::string_view(exeBuf, static_cast<std::size_t>(exeLen))).parent_path();
                    const auto candidate = exeDir / "slangc";
                    if (std::filesystem::exists(candidate)) {
                        slangcPath = candidate;
                    }
                }
            }
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = "slangc";
            }

            auto compileStage = [&](const char* stage, const char* entry, const std::filesystem::path& outSpv) {
                int pipeFds[2]{-1, -1};
                if (::pipe(pipeFds) != 0) {
                    throw std::runtime_error("CustomShaderArtNode: pipe() failed");
                }
                const pid_t pid = ::fork();
                if (pid == 0) {
                    ::close(pipeFds[0]);
                    ::dup2(pipeFds[1], STDOUT_FILENO);
                    ::dup2(pipeFds[1], STDERR_FILENO);
                    ::close(pipeFds[1]);
                    const std::string slangcStr = slangcPath.string();
                    const std::string srcStr = srcPath.string();
                    const std::string outStr = outSpv.string();
                    char* const argv[] = {
                        const_cast<char*>(slangcStr.c_str()),
                        const_cast<char*>(srcStr.c_str()),
                        const_cast<char*>("-target"),
                        const_cast<char*>("spirv"),
                        const_cast<char*>("-profile"),
                        const_cast<char*>("spirv_1_5"),
                        const_cast<char*>("-entry"),
                        const_cast<char*>(entry),
                        const_cast<char*>("-stage"),
                        const_cast<char*>(stage),
                        const_cast<char*>("-o"),
                        const_cast<char*>(outStr.c_str()),
                        nullptr
                    };
                    ::execvp(slangcStr.c_str(), argv);
                    ::_exit(127);
                }
                ::close(pipeFds[1]);
                std::string diag;
                char buf[512];
                ssize_t nRead = 0;
                while ((nRead = ::read(pipeFds[0], buf, sizeof(buf))) > 0) {
                    diag.append(buf, static_cast<std::size_t>(nRead));
                }
                ::close(pipeFds[0]);
                int status = 0;
                ::waitpid(pid, &status, 0);
                if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
                    throw std::runtime_error("CustomShaderArtNode Slang compile failed (" + std::string(stage) + "): " + diag);
                }
            };

            compileStage("vertex", "vertexMain", vertSpvPath);
            compileStage("fragment", "fragmentMain", fragSpvPath);
            vertSpv = readBinary(vertSpvPath);
            fragSpv = readBinary(fragSpvPath);
            if (vertSpv.empty() || fragSpv.empty()) {
                throw std::runtime_error("CustomShaderArtNode: compiled SPIR-V output missing");
            }
        }

        const CustomShaderPair pair = createLinkedShaderPairFromSpirv(
            vertSpv.data(), vertSpv.size(),
            fragSpv.data(), fragSpv.size(),
            pcRange,
            "CustomShaderArtNode: vkCreateShadersEXT failed");
        saveLinkedShaderPairToBin(binPath, h, pair);
        customShaderCache.emplace(h, pair);
        return pair;
    }

    VkShaderEXT GraphicsHub::Impl::compileOrGetCustomBlendShader(std::string_view slangSource) {
        if (slangSource.empty()) {
            return blendShader;
        }
        stucanvas::reflect::ReflectHasher blendHasher(0xB1E4D51AULL);
        blendHasher.add(slangSource);
        const std::uint64_t h = blendHasher.finish64();
        if (auto it = customBlendShaderCache.find(h); it != customBlendShaderCache.end()) {
            return it->second;
        }
        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pcRange.offset = 0;
        pcRange.size = 48;

        const std::string key = "blend_custom_" + std::to_string(h);
        const std::filesystem::path cacheDir = getShaderCacheDirPath();
        std::filesystem::create_directories(cacheDir);
        const std::filesystem::path srcPath = cacheDir / (key + ".slang");
        const std::filesystem::path spvPath = cacheDir / (key + ".comp.spv");

        auto readBinary = [](const std::filesystem::path& p) -> std::vector<std::uint8_t> {
            std::ifstream ifs(p, std::ios::binary | std::ios::ate);
            if (!ifs.is_open()) return {};
            const auto sz = ifs.tellg();
            if (sz <= 0) return {};
            std::vector<std::uint8_t> buf(static_cast<std::size_t>(sz));
            ifs.seekg(0, std::ios::beg);
            ifs.read(reinterpret_cast<char*>(buf.data()), sz);
            return buf;
        };

        std::vector<std::uint8_t> spv = readBinary(spvPath);
        if (spv.empty()) {
            {
                std::ofstream ofs(srcPath, std::ios::binary | std::ios::trunc);
                ofs.write(slangSource.data(), static_cast<std::streamsize>(slangSource.size()));
            }
            std::filesystem::path slangcPath = std::filesystem::current_path() / "third_party/slang/bin/slangc";
#ifdef STUCANVAS_SOURCE_DIR
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = std::filesystem::path(STUCANVAS_SOURCE_DIR) / "third_party/slang/bin/slangc";
            }
#endif
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = "slangc";
            }
            int pipeFds[2]{-1, -1};
            if (::pipe(pipeFds) != 0) {
                throw std::runtime_error("BlendCustomShader: pipe() failed");
            }
            const pid_t pid = ::fork();
            if (pid == 0) {
                ::close(pipeFds[0]);
                ::dup2(pipeFds[1], STDOUT_FILENO);
                ::dup2(pipeFds[1], STDERR_FILENO);
                ::close(pipeFds[1]);
                const std::string slangcStr = slangcPath.string();
                const std::string srcStr = srcPath.string();
                const std::string outStr = spvPath.string();
                char* const argv[] = {
                    const_cast<char*>(slangcStr.c_str()),
                    const_cast<char*>(srcStr.c_str()),
                    const_cast<char*>("-target"),
                    const_cast<char*>("spirv"),
                    const_cast<char*>("-profile"),
                    const_cast<char*>("spirv_1_5"),
                    const_cast<char*>("-entry"),
                    const_cast<char*>("computeMain"),
                    const_cast<char*>("-stage"),
                    const_cast<char*>("compute"),
                    const_cast<char*>("-o"),
                    const_cast<char*>(outStr.c_str()),
                    nullptr};
                ::execvp(slangcStr.c_str(), argv);
                ::_exit(127);
            }
            ::close(pipeFds[1]);
            std::string diag;
            char buf[512];
            ssize_t nRead = 0;
            while ((nRead = ::read(pipeFds[0], buf, sizeof(buf))) > 0) {
                diag.append(buf, static_cast<std::size_t>(nRead));
            }
            ::close(pipeFds[0]);
            int status = 0;
            ::waitpid(pid, &status, 0);
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
                throw std::runtime_error("BlendCustomShader Slang compile failed: " + diag);
            }
            spv = readBinary(spvPath);
            if (spv.empty()) {
                throw std::runtime_error("BlendCustomShader: compiled SPIR-V output missing");
            }
        }

        VkShaderEXT shader = createOrLoadComputeShader(
            key, spv.data(), spv.size(), blendDescLayout, pcRange,
            "BlendCustomShader: vkCreateShadersEXT failed");
        customBlendShaderCache.emplace(h, shader);
        return shader;
    }

    void GraphicsHub::Impl::computeCreaseSplitCornerNormals(
        const double* pPtr,
        std::uint32_t vCount,
        const std::uint32_t* iPtr,
        std::uint32_t tCount,
        std::vector<float>& outCornerNormals) {
        outCornerNormals.resize(static_cast<std::size_t>(tCount) * 9U, 0.0f);
        if (vCount == 0 || tCount == 0 || pPtr == nullptr || iPtr == nullptr) {
            return;
        }
        std::vector<float> faceNormals(static_cast<std::size_t>(tCount) * 3U, 0.0f);
        std::vector<std::vector<std::uint32_t>> vertFaces(vCount);
        for (std::uint32_t t = 0; t < tCount; ++t) {
            const std::uint32_t i0 = iPtr[t * 3U + 0U];
            const std::uint32_t i1 = iPtr[t * 3U + 1U];
            const std::uint32_t i2 = iPtr[t * 3U + 2U];
            if (i0 >= vCount || i1 >= vCount || i2 >= vCount) continue;
            const float ax = static_cast<float>(pPtr[i1 * 3U + 0U] - pPtr[i0 * 3U + 0U]);
            const float ay = static_cast<float>(pPtr[i1 * 3U + 1U] - pPtr[i0 * 3U + 1U]);
            const float az = static_cast<float>(pPtr[i1 * 3U + 2U] - pPtr[i0 * 3U + 2U]);
            const float bx = static_cast<float>(pPtr[i2 * 3U + 0U] - pPtr[i0 * 3U + 0U]);
            const float by = static_cast<float>(pPtr[i2 * 3U + 1U] - pPtr[i0 * 3U + 1U]);
            const float bz = static_cast<float>(pPtr[i2 * 3U + 2U] - pPtr[i0 * 3U + 2U]);
            float nx = ay * bz - az * by;
            float ny = az * bx - ax * bz;
            float nz = ax * by - ay * bx;
            const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len > 1e-12f) {
                nx /= len;
                ny /= len;
                nz /= len;
            } else {
                ny = 1.0f;
            }
            faceNormals[t * 3U + 0U] = nx;
            faceNormals[t * 3U + 1U] = ny;
            faceNormals[t * 3U + 2U] = nz;
            vertFaces[i0].push_back(t);
            vertFaces[i1].push_back(t);
            vertFaces[i2].push_back(t);
        }

        constexpr float kCreaseCos = 0.819152f; // cos(35 deg)
        for (std::uint32_t t = 0; t < tCount; ++t) {
            const float fnx = faceNormals[t * 3U + 0U];
            const float fny = faceNormals[t * 3U + 1U];
            const float fnz = faceNormals[t * 3U + 2U];
            for (std::uint32_t c = 0; c < 3U; ++c) {
                const std::uint32_t vi = iPtr[t * 3U + c];
                float snx = 0.0f, sny = 0.0f, snz = 0.0f;
                if (vi < vCount) {
                    for (const std::uint32_t adj : vertFaces[vi]) {
                        const float anx = faceNormals[adj * 3U + 0U];
                        const float any = faceNormals[adj * 3U + 1U];
                        const float anz = faceNormals[adj * 3U + 2U];
                        if (fnx * anx + fny * any + fnz * anz >= kCreaseCos) {
                            snx += anx;
                            sny += any;
                            snz += anz;
                        }
                    }
                }
                const float slen = std::sqrt(snx * snx + sny * sny + snz * snz);
                if (slen > 1e-12f) {
                    snx /= slen;
                    sny /= slen;
                    snz /= slen;
                } else {
                    snx = fnx;
                    sny = fny;
                    snz = fnz;
                }
                const std::size_t outIdx = (static_cast<std::size_t>(t) * 3U + c) * 3U;
                outCornerNormals[outIdx + 0U] = snx;
                outCornerNormals[outIdx + 1U] = sny;
                outCornerNormals[outIdx + 2U] = snz;
            }
        }
    }

    GraphicsHub::Impl::Impl(const GraphicsHubConfig& config)
        : enableShaderCache(config.enableShaderBinaryCache) {
        if (config.enableWindowPresentation) {
            if (!SDL_Init(SDL_INIT_VIDEO)) {
                throw std::runtime_error(
                    std::string("GraphicsHub: SDL_Init(SDL_INIT_VIDEO) failed: ") + SDL_GetError());
            }
            sdlInitialized = true;
        }
        std::uint32_t loaderApi = VK_API_VERSION_1_0;
        vkEnumerateInstanceVersion(&loaderApi);
        std::uint32_t apiVersion = config.vulkanApiVersion != 0
            ? config.vulkanApiVersion
            : std::min<std::uint32_t>(loaderApi, VK_API_VERSION_1_4);

        // Enumerate available instance layers
        std::uint32_t layerCount = 0;
        vkEnumerateInstanceLayerProperties(&layerCount, nullptr);
        std::vector<VkLayerProperties> availableLayers(layerCount);
        if (layerCount > 0) {
            vkEnumerateInstanceLayerProperties(&layerCount, availableLayers.data());
        }

        std::vector<const char*> enabledLayers;
        if (config.enableValidation) {
            for (const auto& layer : availableLayers) {
                if (std::strcmp(layer.layerName, kValidationLayerName) == 0) {
                    enabledLayers.push_back(kValidationLayerName);
                    validationActive = true;
                    break;
                }
            }
        }

        // Enumerate available instance extensions
        std::uint32_t extCount = 0;
        vkEnumerateInstanceExtensionProperties(nullptr, &extCount, nullptr);
        std::vector<VkExtensionProperties> availableExts(extCount);
        if (extCount > 0) {
            vkEnumerateInstanceExtensionProperties(nullptr, &extCount, availableExts.data());
        }

        std::vector<const char*> enabledInstanceExts;
        bool hasDebugUtils = false;
        if (config.enableValidation) {
            for (const auto& ext : availableExts) {
                if (std::strcmp(ext.extensionName, VK_EXT_DEBUG_UTILS_EXTENSION_NAME) == 0) {
                    enabledInstanceExts.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
                    hasDebugUtils = true;
                    break;
                }
            }
        }
        if (sdlInitialized) {
            Uint32 sdlExtCount = 0;
            const char* const* sdlExts = SDL_Vulkan_GetInstanceExtensions(&sdlExtCount);
            if (sdlExts == nullptr || sdlExtCount == 0) {
                cleanup();
                throw std::runtime_error(
                    std::string("GraphicsHub: SDL_Vulkan_GetInstanceExtensions failed: ") + SDL_GetError());
            }
            for (Uint32 i = 0; i < sdlExtCount; ++i) {
                const char* extName = sdlExts[i];
                bool alreadyAdded = false;
                for (const char* existing : enabledInstanceExts) {
                    if (std::strcmp(existing, extName) == 0) {
                        alreadyAdded = true;
                        break;
                    }
                }
                if (!alreadyAdded) {
                    enabledInstanceExts.push_back(extName);
                }
            }
        }

        VkApplicationInfo appInfo{};
        appInfo.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
        appInfo.pApplicationName = "StuCanvas";
        appInfo.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
        appInfo.pEngineName = "StuCanvasGraphicsHub";
        appInfo.engineVersion = VK_MAKE_VERSION(1, 0, 0);
        appInfo.apiVersion = apiVersion;

        VkInstanceCreateInfo instInfo{};
        instInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
        instInfo.pApplicationInfo = &appInfo;
        instInfo.enabledLayerCount = static_cast<std::uint32_t>(enabledLayers.size());
        instInfo.ppEnabledLayerNames = enabledLayers.empty() ? nullptr : enabledLayers.data();
        instInfo.enabledExtensionCount = static_cast<std::uint32_t>(enabledInstanceExts.size());
        instInfo.ppEnabledExtensionNames = enabledInstanceExts.empty() ? nullptr : enabledInstanceExts.data();

        VkDebugUtilsMessengerCreateInfoEXT debugInfo{};
        if (hasDebugUtils) {
            debugInfo.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
            debugInfo.messageSeverity =
                VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
            debugInfo.messageType =
                VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
            debugInfo.pfnUserCallback = &debugMessengerCallback;
            debugInfo.pUserData = &validationErrorCount;
            instInfo.pNext = &debugInfo;
        }

        if (vkCreateInstance(&instInfo, nullptr, &instance) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateInstance failed");
        }

        if (hasDebugUtils) {
            auto createMessenger = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(instance, "vkCreateDebugUtilsMessengerEXT"));
            if (createMessenger != nullptr &&
                createMessenger(instance, &debugInfo, nullptr, &debugMessenger) == VK_SUCCESS) {
                messengerActive = true;
            }
        }

        // Pick best physical device
        std::uint32_t physCount = 0;
        vkEnumeratePhysicalDevices(instance, &physCount, nullptr);
        if (physCount == 0) {
            cleanup();
            throw std::runtime_error("GraphicsHub: no Vulkan physical devices found");
        }
        std::vector<VkPhysicalDevice> physDevices(physCount);
        vkEnumeratePhysicalDevices(instance, &physCount, physDevices.data());

        int bestScore = -1;
        for (VkPhysicalDevice candidate : physDevices) {
            VkPhysicalDeviceProperties props{};
            vkGetPhysicalDeviceProperties(candidate, &props);

            std::uint32_t qfCount = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(candidate, &qfCount, nullptr);
            std::vector<VkQueueFamilyProperties> qfs(qfCount);
            vkGetPhysicalDeviceQueueFamilyProperties(candidate, &qfCount, qfs.data());

            std::uint32_t gfxFamily = UINT32_MAX;
            std::uint32_t vidEncFamily = UINT32_MAX;
            std::uint32_t vidEncCount = 0;
            for (std::uint32_t i = 0; i < qfCount; ++i) {
                if (gfxFamily == UINT32_MAX && (qfs[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0) {
                    gfxFamily = i;
                }
                if (vidEncFamily == UINT32_MAX && (qfs[i].queueFlags & VK_QUEUE_VIDEO_ENCODE_BIT_KHR) != 0) {
                    vidEncFamily = i;
                    vidEncCount = qfs[i].queueCount;
                }
            }
            if (gfxFamily == UINT32_MAX) {
                continue;
            }

            int score = 10;
            if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
                score += 1000;
            } else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) {
                score += 100;
            }
            if (score > bestScore) {
                bestScore = score;
                physicalDevice = candidate;
                graphicsQueueFamily = gfxFamily;
                videoEncodeQueueFamily = vidEncFamily;
                videoEncodeQueueCount = vidEncCount;
                deviceNameStr = props.deviceName;
                gpuVendorId = props.vendorID;
                gpuDeviceId = props.deviceID;
                gpuDriverVersion = props.driverVersion;
                apiVersion = std::min(apiVersion, props.apiVersion);
                vulkanApiVersion = apiVersion;
            }
        }

        if (physicalDevice == VK_NULL_HANDLE) {
            cleanup();
            throw std::runtime_error("GraphicsHub: no physical device with graphics queue found");
        }

        {
            VkPhysicalDeviceShaderObjectPropertiesEXT shaderObjProps{};
            shaderObjProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_OBJECT_PROPERTIES_EXT;
            VkPhysicalDeviceProperties2 props2{};
            props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            props2.pNext = &shaderObjProps;
            vkGetPhysicalDeviceProperties2(physicalDevice, &props2);
            std::memcpy(gpuPipelineCacheUuid.data(), props2.properties.pipelineCacheUUID, VK_UUID_SIZE);
            std::memcpy(gpuShaderBinaryUuid.data(), shaderObjProps.shaderBinaryUUID, VK_UUID_SIZE);
            gpuShaderBinaryVersion = shaderObjProps.shaderBinaryVersion;

            supportedMsaaMask = props2.properties.limits.framebufferColorSampleCounts &
                                props2.properties.limits.framebufferDepthSampleCounts;
            if ((supportedMsaaMask & VK_SAMPLE_COUNT_8_BIT) != 0U) {
                maxSupportedMsaaSamples = 8U;
            } else if ((supportedMsaaMask & VK_SAMPLE_COUNT_4_BIT) != 0U) {
                maxSupportedMsaaSamples = 4U;
            } else if ((supportedMsaaMask & VK_SAMPLE_COUNT_2_BIT) != 0U) {
                maxSupportedMsaaSamples = 2U;
            } else {
                maxSupportedMsaaSamples = 1U;
            }
            const std::uint8_t cfgMsaa = (config.msaaSamples == 0U) ? 8U : config.msaaSamples;
            defaultMsaaSamples.store(clampMsaaSamples(cfgMsaa), std::memory_order_relaxed);
        }

        std::uint32_t devExtCount = 0;
        vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &devExtCount, nullptr);
        std::vector<VkExtensionProperties> availableDevExts(devExtCount);
        if (devExtCount > 0) {
            vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &devExtCount, availableDevExts.data());
        }

        std::vector<const char*> enabledDevExts;
        bool hasVideoMaint1 = false;
        bool hasExtMem = false, hasExtMemFd = false, hasExtSem = false, hasExtSemFd = false;
        const std::array<const char*, 6> kDesiredVideoExts = {
            VK_KHR_VIDEO_QUEUE_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_QUEUE_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_H264_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_H265_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_AV1_EXTENSION_NAME,
            VK_KHR_VIDEO_MAINTENANCE_1_EXTENSION_NAME,
        };
        for (const auto& ext : availableDevExts) {
            if (std::strcmp(ext.extensionName, VK_EXT_SHADER_OBJECT_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_EXT_SHADER_OBJECT_EXTENSION_NAME);
                shaderObjectEnabled = true;
            } else if (std::strcmp(ext.extensionName, VK_EXT_EXTERNAL_MEMORY_HOST_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_EXT_EXTERNAL_MEMORY_HOST_EXTENSION_NAME);
                externalMemoryHostEnabled = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_MEMORY_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_MEMORY_EXTENSION_NAME);
                hasExtMem = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME);
                hasExtMemFd = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_SEMAPHORE_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_SEMAPHORE_EXTENSION_NAME);
                hasExtSem = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME);
                hasExtSemFd = true;
            } else if (sdlInitialized && std::strcmp(ext.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
                windowPresentationEnabled = true;
            } else {
                for (const char* vext : kDesiredVideoExts) {
                    if (std::strcmp(ext.extensionName, vext) == 0) {
                        enabledDevExts.push_back(vext);
                        if (std::strcmp(vext, VK_KHR_VIDEO_MAINTENANCE_1_EXTENSION_NAME) == 0) {
                            hasVideoMaint1 = true;
                        }
                        break;
                    }
                }
            }
        }
        externalInteropEnabled = hasExtMem && hasExtMemFd && hasExtSem && hasExtSemFd;
        if (sdlInitialized && !windowPresentationEnabled) {
            cleanup();
            throw std::runtime_error("GraphicsHub: VK_KHR_swapchain extension not supported");
        }

        const float queuePriority = 1.0f;
        std::vector<VkDeviceQueueCreateInfo> queueInfos;
        {
            VkDeviceQueueCreateInfo q{};
            q.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
            q.queueFamilyIndex = graphicsQueueFamily;
            q.queueCount = 1;
            q.pQueuePriorities = &queuePriority;
            queueInfos.push_back(q);
        }
        if (videoEncodeQueueFamily != UINT32_MAX && videoEncodeQueueFamily != graphicsQueueFamily) {
            VkDeviceQueueCreateInfo q{};
            q.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
            q.queueFamilyIndex = videoEncodeQueueFamily;
            q.queueCount = 1;
            q.pQueuePriorities = &queuePriority;
            queueInfos.push_back(q);
        }

        VkPhysicalDeviceVideoMaintenance1FeaturesKHR videoMaint1Feat{};
        videoMaint1Feat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VIDEO_MAINTENANCE_1_FEATURES_KHR;
        videoMaint1Feat.videoMaintenance1 = VK_TRUE;

        VkPhysicalDeviceShaderObjectFeaturesEXT shaderObjFeat{};
        shaderObjFeat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_OBJECT_FEATURES_EXT;
        shaderObjFeat.shaderObject = VK_TRUE;
        if (hasVideoMaint1) {
            shaderObjFeat.pNext = &videoMaint1Feat;
        }

        VkPhysicalDeviceVulkan13Features vk13Feat{};
        vk13Feat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
        vk13Feat.synchronization2 = VK_TRUE;
        vk13Feat.dynamicRendering = VK_TRUE;
        if (shaderObjectEnabled) {
            vk13Feat.pNext = &shaderObjFeat;
        } else if (hasVideoMaint1) {
            vk13Feat.pNext = &videoMaint1Feat;
        }

        VkPhysicalDeviceVulkan12Features vk12Feat{};
        vk12Feat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
        vk12Feat.timelineSemaphore = VK_TRUE;
        vk12Feat.bufferDeviceAddress = VK_TRUE;
        vk12Feat.pNext = &vk13Feat;

        VkPhysicalDeviceFeatures2 features2{};
        features2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
        features2.features.shaderStorageImageReadWithoutFormat = VK_TRUE;
        features2.features.shaderStorageImageWriteWithoutFormat = VK_TRUE;
        features2.pNext = &vk12Feat;

        VkDeviceCreateInfo devInfo{};
        devInfo.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        devInfo.pNext = &features2;
        devInfo.queueCreateInfoCount = static_cast<std::uint32_t>(queueInfos.size());
        devInfo.pQueueCreateInfos = queueInfos.data();
        devInfo.enabledExtensionCount = static_cast<std::uint32_t>(enabledDevExts.size());
        devInfo.ppEnabledExtensionNames = enabledDevExts.empty() ? nullptr : enabledDevExts.data();

        if (vkCreateDevice(physicalDevice, &devInfo, nullptr, &device) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vkCreateDevice failed");
        }

        vkGetDeviceQueue(device, graphicsQueueFamily, 0, &graphicsQueue);

        VkSemaphoreTypeCreateInfo semTypeInfo{};
        semTypeInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO;
        semTypeInfo.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
        semTypeInfo.initialValue = 0;
        VkSemaphoreCreateInfo semInfo{};
        semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        semInfo.pNext = &semTypeInfo;
        if (vkCreateSemaphore(device, &semInfo, nullptr, &timelineSemaphore) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vkCreateSemaphore (timeline) failed");
        }

        if (shaderObjectEnabled) {
            pfnCreateShaders = reinterpret_cast<PFN_vkCreateShadersEXT>(
                vkGetDeviceProcAddr(device, "vkCreateShadersEXT"));
            pfnGetShaderBinaryData = reinterpret_cast<PFN_vkGetShaderBinaryDataEXT>(
                vkGetDeviceProcAddr(device, "vkGetShaderBinaryDataEXT"));
            pfnDestroyShader = reinterpret_cast<PFN_vkDestroyShaderEXT>(
                vkGetDeviceProcAddr(device, "vkDestroyShaderEXT"));
            pfnCmdBindShaders = reinterpret_cast<PFN_vkCmdBindShadersEXT>(
                vkGetDeviceProcAddr(device, "vkCmdBindShadersEXT"));
            pfnCmdSetPolygonModeEXT = reinterpret_cast<PFN_vkCmdSetPolygonModeEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetPolygonModeEXT"));
            pfnCmdSetRasterizationSamplesEXT = reinterpret_cast<PFN_vkCmdSetRasterizationSamplesEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetRasterizationSamplesEXT"));
            pfnCmdSetSampleMaskEXT = reinterpret_cast<PFN_vkCmdSetSampleMaskEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetSampleMaskEXT"));
            pfnCmdSetAlphaToCoverageEnableEXT = reinterpret_cast<PFN_vkCmdSetAlphaToCoverageEnableEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetAlphaToCoverageEnableEXT"));
            pfnCmdSetColorBlendEnableEXT = reinterpret_cast<PFN_vkCmdSetColorBlendEnableEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetColorBlendEnableEXT"));
            pfnCmdSetColorBlendEquationEXT = reinterpret_cast<PFN_vkCmdSetColorBlendEquationEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetColorBlendEquationEXT"));
            pfnCmdSetColorWriteMaskEXT = reinterpret_cast<PFN_vkCmdSetColorWriteMaskEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetColorWriteMaskEXT"));
            pfnCmdSetVertexInputEXT = reinterpret_cast<PFN_vkCmdSetVertexInputEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetVertexInputEXT"));
            if (pfnCreateShaders == nullptr || pfnGetShaderBinaryData == nullptr ||
                pfnDestroyShader == nullptr || pfnCmdBindShaders == nullptr) {
                shaderObjectEnabled = false;
            }
        }
        if (externalMemoryHostEnabled) {
            pfnGetMemoryHostPointerPropertiesEXT = reinterpret_cast<PFN_vkGetMemoryHostPointerPropertiesEXT>(
                vkGetDeviceProcAddr(device, "vkGetMemoryHostPointerPropertiesEXT"));
            VkPhysicalDeviceExternalMemoryHostPropertiesEXT hostProps{};
            hostProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_MEMORY_HOST_PROPERTIES_EXT;
            VkPhysicalDeviceProperties2 props2{};
            props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            props2.pNext = &hostProps;
            vkGetPhysicalDeviceProperties2(physicalDevice, &props2);
            if (hostProps.minImportedHostPointerAlignment > 0U) {
                minImportedHostPointerAlignment = static_cast<std::size_t>(hostProps.minImportedHostPointerAlignment);
            }
            if (pfnGetMemoryHostPointerPropertiesEXT == nullptr) {
                externalMemoryHostEnabled = false;
            }
        }

        if (!config.cacheDirectory.empty()) {
            cacheDirStr = config.cacheDirectory;
        } else {
            struct passwd pw{};
            struct passwd* pwPtr = nullptr;
            std::array<char, 4096> pwBuf{};
            if (::getpwuid_r(::getuid(), &pw, pwBuf.data(), pwBuf.size(), &pwPtr) == 0 &&
                pwPtr != nullptr && pwPtr->pw_dir != nullptr && pwPtr->pw_dir[0] != '\0') {
                cacheDirStr = (std::filesystem::path(pwPtr->pw_dir) / ".StuCanvas" / "cache").string();
            } else {
                cacheDirStr = (std::filesystem::current_path() / ".StuCanvas" / "cache").string();
            }
        }
        if (externalInteropEnabled) {
            pfnGetMemoryFdKHR = reinterpret_cast<PFN_vkGetMemoryFdKHR>(
                vkGetDeviceProcAddr(device, "vkGetMemoryFdKHR"));
            pfnGetSemaphoreFdKHR = reinterpret_cast<PFN_vkGetSemaphoreFdKHR>(
                vkGetDeviceProcAddr(device, "vkGetSemaphoreFdKHR"));
            if (!pfnGetMemoryFdKHR || !pfnGetSemaphoreFdKHR) {
                externalInteropEnabled = false;
            }
        }
        configuredVortexOptixIrPath = config.vortexOptixIrPath;

        if (shaderObjectEnabled) {
            initBlendPipeline();
            initNv12Pipeline();
            initVectorPipelines();
        }

        if (videoEncodeQueueFamily != UINT32_MAX && videoEncodeQueueCount > 0) {
            detail::ffmpeg::FfmpegVulkanInitInfo ffInfo{};
            ffInfo.instance = instance;
            ffInfo.physicalDevice = physicalDevice;
            ffInfo.device = device;
            ffInfo.graphicsQueueFamily = graphicsQueueFamily;
            ffInfo.graphicsQueueCount = 1;
            ffInfo.videoEncodeQueueFamily = videoEncodeQueueFamily;
            ffInfo.videoEncodeQueueCount = 1;
            ffInfo.instanceExtensions = enabledInstanceExts;
            ffInfo.deviceExtensions = enabledDevExts;
            ffmpegCtx = std::make_unique<detail::ffmpeg::FfmpegVulkanEncoderContext>(ffInfo);
        }

        VkCommandPoolCreateInfo poolInfo{};
        poolInfo.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        poolInfo.queueFamilyIndex = graphicsQueueFamily;
        poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        if (vkCreateCommandPool(device, &poolInfo, nullptr, &commandPool) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vkCreateCommandPool failed");
        }

        if (detail::vma::createAllocator(apiVersion, physicalDevice, device, instance, &allocator) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vmaCreateAllocator failed");
        }

        skiaAllocator = sk_make_sp<SkiaVmaAllocator>(allocator);

        auto getProc = [](const char* procName, VkInstance inst, VkDevice dev) -> PFN_vkVoidFunction {
            if (dev != VK_NULL_HANDLE) {
                return vkGetDeviceProcAddr(dev, procName);
            }
            return vkGetInstanceProcAddr(inst, procName);
        };

        vkExtensions.init(getProc,
                          instance,
                          physicalDevice,
                          static_cast<uint32_t>(enabledInstanceExts.size()),
                          enabledInstanceExts.empty() ? nullptr : enabledInstanceExts.data(),
                          static_cast<uint32_t>(enabledDevExts.size()),
                          enabledDevExts.empty() ? nullptr : enabledDevExts.data());

        skgpu::VulkanBackendContext backendCtx{};
        backendCtx.fInstance = instance;
        backendCtx.fPhysicalDevice = physicalDevice;
        backendCtx.fDevice = device;
        backendCtx.fQueue = graphicsQueue;
        backendCtx.fGraphicsQueueIndex = graphicsQueueFamily;
        backendCtx.fMaxAPIVersion = apiVersion;
        backendCtx.fVkExtensions = &vkExtensions;
        backendCtx.fDeviceFeatures2 = &features2;
        backendCtx.fMemoryAllocator = skiaAllocator;
        backendCtx.fGetProc = getProc;

        grContext = GrDirectContexts::MakeVulkan(backendCtx);
        if (!grContext) {
            cleanup();
            throw std::runtime_error("GraphicsHub: GrDirectContexts::MakeVulkan failed");
        }

        batchQueueCapacity = std::max<std::size_t>(1, config.maxFramesInFlight);
        gpuWorkerThread = std::jthread([this](std::stop_token) {
            runGpuWorker();
        });
    }

    GraphicsHub::Impl::~Impl() {
        stopGpuWorker();
        cleanup();
        vortexRenderer.reset();
    }

    std::uint64_t GraphicsHub::Impl::estimateSlotBytes(const ImageSlot& slot) noexcept {
        if (!slot.alive) {
            return 0;
        }
        const std::uint64_t pixels = static_cast<std::uint64_t>(slot.width) * slot.height;
        const std::uint64_t samples = std::max<std::uint64_t>(1, slot.msaaSamples);
        std::uint64_t bytes = pixels * 4ULL * samples;
        if (slot.depthImage != VK_NULL_HANDLE) {
            bytes += pixels * 4ULL * samples;
        }
        return bytes;
    }

    void GraphicsHub::Impl::destroyImageSlot(ImageSlot& slot) noexcept {
        if (slot.colorView != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyImageView(device, slot.colorView, nullptr);
            slot.colorView = VK_NULL_HANDLE;
        }
        if (slot.depthView != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyImageView(device, slot.depthView, nullptr);
            slot.depthView = VK_NULL_HANDLE;
        }
        if (slot.vortexDoneSemFd >= 0) {
            ::close(slot.vortexDoneSemFd);
            slot.vortexDoneSemFd = -1;
        }
        if (slot.vortexDoneSem != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroySemaphore(device, slot.vortexDoneSem, nullptr);
            slot.vortexDoneSem = VK_NULL_HANDLE;
        }
        if (slot.exportedMemoryFd >= 0) {
            ::close(slot.exportedMemoryFd);
            slot.exportedMemoryFd = -1;
        }
        if (slot.dedicatedMemory != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            if (slot.image != VK_NULL_HANDLE) {
                vkDestroyImage(device, slot.image, nullptr);
                slot.image = VK_NULL_HANDLE;
            }
            vkFreeMemory(device, slot.dedicatedMemory, nullptr);
            slot.dedicatedMemory = VK_NULL_HANDLE;
        } else if (allocator != nullptr && slot.image != VK_NULL_HANDLE) {
            detail::vma::destroyImage(allocator, slot.image, slot.allocation);
        }
        if (allocator != nullptr && slot.depthImage != VK_NULL_HANDLE) {
            detail::vma::destroyImage(allocator, slot.depthImage, slot.depthAllocation);
        }
        const std::uint32_t nextGen = slot.generation + 1U;
        slot = ImageSlot{};
        slot.generation = nextGen;
    }

    GpuImageHandle GraphicsHub::Impl::makeImageHandle(std::size_t slotIdx, std::uint32_t generation) {
        std::weak_ptr<Impl> weakSelf = weak_from_this();
        std::shared_ptr<const void> owner(
            this,
            [weakSelf, slotIdx, generation](const void*) noexcept {
                if (auto self = weakSelf.lock()) {
                    std::lock_guard<std::mutex> lock(self->poolMutex);
                    if (slotIdx < self->images.size()) {
                        auto& s = self->images[slotIdx];
                        if (s.alive && s.generation == generation) {
                            s.inPool = true;
                            s.pendingWrite = false;
                            s.lastUsedEpoch = self->currentEpoch;
                        }
                    }
                }
            });
        return GpuImageHandle{
            static_cast<std::uint32_t>(slotIdx + 1),
            generation,
            std::move(owner),
        };
    }

    void GraphicsHub::Impl::reclaimCompleted(bool forceAll) noexcept {
        if (device == VK_NULL_HANDLE) {
            return;
        }
        std::uint64_t completed = 0;
        if (!forceAll && timelineSemaphore != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        } else if (forceAll) {
            completed = UINT64_MAX;
        }

        std::vector<RetiredGpuResources> finished;
        while (!retireQueue.empty()) {
            auto& r = retireQueue.front();
            if (!forceAll && r.signalValue > completed) {
                break;
            }
            if (r.cmd != VK_NULL_HANDLE) {
                vkFreeCommandBuffers(device, commandPool, 1, &r.cmd);
            }
            if (r.ownsDescPool && r.descPool != VK_NULL_HANDLE) {
                vkDestroyDescriptorPool(device, r.descPool, nullptr);
            } else if (r.descSet != VK_NULL_HANDLE) {
                vkFreeDescriptorSets(device, r.descPool != VK_NULL_HANDLE ? r.descPool : blendDescPool, 1, &r.descSet);
            }
            for (VkImageView v : r.views) {
                if (v != VK_NULL_HANDLE) {
                    vkDestroyImageView(device, v, nullptr);
                }
            }
            if (r.fb != VK_NULL_HANDLE) {
                vkDestroyFramebuffer(device, r.fb, nullptr);
            }
            if (r.layerBuf != VK_NULL_HANDLE && allocator != nullptr) {
                detail::vma::destroyBuffer(allocator, r.layerBuf, r.layerAlloc);
            }
            if (allocator != nullptr) {
                for (auto& [ebuf, ealloc] : r.extraBuffers) {
                    if (ebuf != VK_NULL_HANDLE) {
                        detail::vma::destroyBuffer(allocator, ebuf, ealloc);
                    }
                }
            }
            finished.push_back(std::move(r));
            retireQueue.pop_front();
        }
        // Drop pinnedHandles outside poolMutex so refcount-0 deleters return slots to inPool immediately.
        finished.clear();

        std::lock_guard<std::mutex> lock(poolMutex);
        std::uint64_t idlePoolBytes = 0;
        for (auto& slot : images) {
            if (!slot.alive || !slot.inPool || slot.pendingWrite) {
                continue;
            }
            if (slot.lastSignalVal <= completed &&
                (forceAll || (currentEpoch.load(std::memory_order_relaxed) >= slot.lastUsedEpoch + 600U))) {
                destroyImageSlot(slot);
            } else if (slot.lastSignalVal <= completed) {
                idlePoolBytes += estimateSlotBytes(slot);
            }
        }
        if (!forceAll && idlePoolBytes > kMaxIdlePoolBytes) {
            std::vector<std::size_t> idleCandidates;
            for (std::size_t i = 0; i < images.size(); ++i) {
                const auto& slot = images[i];
                if (slot.alive && slot.inPool && !slot.pendingWrite && slot.lastSignalVal <= completed) {
                    idleCandidates.push_back(i);
                }
            }
            std::sort(idleCandidates.begin(), idleCandidates.end(), [&](std::size_t a, std::size_t b) {
                return images[a].lastUsedEpoch < images[b].lastUsedEpoch;
            });
            for (std::size_t idx : idleCandidates) {
                if (idlePoolBytes <= kMaxIdlePoolBytes) {
                    break;
                }
                const std::uint64_t freed = estimateSlotBytes(images[idx]);
                destroyImageSlot(images[idx]);
                idlePoolBytes = (idlePoolBytes > freed) ? (idlePoolBytes - freed) : 0;
            }
        }
        std::uint64_t idleBufBytes = 0;
        for (auto& bslot : buffers) {
            if (!bslot.alive || !bslot.inPool) {
                continue;
            }
            if (bslot.lastSignalVal <= completed &&
                (forceAll || (currentEpoch.load(std::memory_order_relaxed) >= bslot.lastUsedEpoch + 64U))) {
                if (allocator != nullptr && bslot.buffer != VK_NULL_HANDLE) {
                    detail::vma::destroyBuffer(allocator, bslot.buffer, bslot.allocation);
                }
                bslot = BufferSlot{};
            } else if (bslot.lastSignalVal <= completed) {
                idleBufBytes += bslot.sizeBytes;
            }
        }
        if (!forceAll && idleBufBytes > kMaxIdleBufferPoolBytes) {
            std::vector<std::size_t> idleBufs;
            for (std::size_t i = 0; i < buffers.size(); ++i) {
                const auto& bslot = buffers[i];
                if (bslot.alive && bslot.inPool && bslot.lastSignalVal <= completed) {
                    idleBufs.push_back(i);
                }
            }
            std::sort(idleBufs.begin(), idleBufs.end(), [&](std::size_t a, std::size_t b) {
                return buffers[a].lastUsedEpoch < buffers[b].lastUsedEpoch;
            });
            for (std::size_t idx : idleBufs) {
                if (idleBufBytes <= kMaxIdleBufferPoolBytes) {
                    break;
                }
                const std::uint64_t freed = buffers[idx].sizeBytes;
                if (allocator != nullptr && buffers[idx].buffer != VK_NULL_HANDLE) {
                    detail::vma::destroyBuffer(allocator, buffers[idx].buffer, buffers[idx].allocation);
                }
                buffers[idx] = BufferSlot{};
                idleBufBytes = (idleBufBytes > freed) ? (idleBufBytes - freed) : 0;
            }
        }
    }

    VkImageView GraphicsHub::Impl::getOrCreateImageColorView(ImageSlot& slot) {
        if (slot.colorView != VK_NULL_HANDLE) {
            return slot.colorView;
        }
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = slot.image;
        vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
        vi.format = VK_FORMAT_R8G8B8A8_UNORM;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        if (vkCreateImageView(device, &vi, nullptr, &slot.colorView) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateImageView(color) failed");
        }
        return slot.colorView;
    }

    VkImageView GraphicsHub::Impl::getOrCreateImageDepthView(ImageSlot& slot) {
        if (slot.depthView != VK_NULL_HANDLE) {
            return slot.depthView;
        }
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = slot.depthImage;
        vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
        vi.format = VK_FORMAT_D32_SFLOAT;
        vi.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
        if (vkCreateImageView(device, &vi, nullptr, &slot.depthView) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateImageView(depth) failed");
        }
        return slot.depthView;
    }

    std::size_t GraphicsHub::Impl::acquirePooledHostBuffer(VkDeviceSize minBytes,
                                                           VkBufferUsageFlags usage,
                                                           VkBuffer& outBuffer,
                                                           void*& outAllocation,
                                                           VkDeviceAddress& outDeviceAddress) {
        const VkDeviceSize reqBytes = std::max<VkDeviceSize>(256U, minBytes);
        std::uint64_t completed = 0;
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        }
        {
            std::lock_guard<std::mutex> lock(poolMutex);
            std::size_t bestIdx = SIZE_MAX;
            std::uint64_t bestSize = UINT64_MAX;
            const std::uint64_t maxAcceptable = reqBytes * 4ULL + 4096ULL;
            for (std::size_t i = 0; i < buffers.size(); ++i) {
                auto& b = buffers[i];
                if (b.alive && b.inPool && b.hostVisible && b.usage == usage &&
                    b.sizeBytes >= reqBytes && b.sizeBytes <= maxAcceptable &&
                    b.lastSignalVal <= completed && b.sizeBytes < bestSize) {
                    bestIdx = i;
                    bestSize = b.sizeBytes;
                }
            }
            if (bestIdx != SIZE_MAX) {
                auto& b = buffers[bestIdx];
                b.inPool = false;
                b.lastUsedEpoch = currentEpoch.load(std::memory_order_relaxed);
                outBuffer = b.buffer;
                outAllocation = b.allocation;
                outDeviceAddress = b.deviceAddress;
                return bestIdx;
            }
        }
        // Round up to next power-of-two bucket (>= 256 B) for high pool hit rates across varying batch sizes.
        VkDeviceSize allocBytes = 256U;
        while (allocBytes < reqBytes && allocBytes < (1ULL << 30)) {
            allocBytes <<= 1U;
        }
        if (allocBytes < reqBytes) {
            allocBytes = reqBytes;
        }
        VkBufferCreateInfo bInfo{};
        bInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bInfo.size = allocBytes;
        bInfo.usage = usage;
        bInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

        VkBuffer buf = VK_NULL_HANDLE;
        void* alloc = nullptr;
        if (detail::vma::createBuffer(allocator, &bInfo, true, &buf, &alloc) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: acquirePooledHostBuffer vmaCreateBuffer failed");
        }
        VkDeviceAddress bda = 0;
        if ((usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) != 0U) {
            VkBufferDeviceAddressInfo addrInfo{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, nullptr, buf};
            bda = vkGetBufferDeviceAddress(device, &addrInfo);
        }
        std::lock_guard<std::mutex> lock(poolMutex);
        BufferSlot slot{};
        slot.alive = true;
        slot.inPool = false;
        slot.hostVisible = true;
        slot.sizeBytes = allocBytes;
        slot.usage = usage;
        slot.buffer = buf;
        slot.allocation = alloc;
        slot.deviceAddress = bda;
        slot.lastUsedEpoch = currentEpoch.load(std::memory_order_relaxed);
        for (std::size_t i = 0; i < buffers.size(); ++i) {
            if (!buffers[i].alive) {
                buffers[i] = slot;
                outBuffer = buf;
                outAllocation = alloc;
                outDeviceAddress = bda;
                return i;
            }
        }
        buffers.push_back(slot);
        outBuffer = buf;
        outAllocation = alloc;
        outDeviceAddress = bda;
        return buffers.size() - 1U;
    }

    void GraphicsHub::Impl::releasePooledHostBuffer(std::size_t slotIdx, std::uint64_t signalVal) noexcept {
        std::lock_guard<std::mutex> lock(poolMutex);
        if (slotIdx < buffers.size() && buffers[slotIdx].alive) {
            auto& b = buffers[slotIdx];
            b.lastSignalVal = std::max(b.lastSignalVal, signalVal);
            b.lastUsedEpoch = currentEpoch.load(std::memory_order_relaxed);
            b.inPool = true;
        }
    }

    void GraphicsHub::Impl::signalTimelineEmpty(std::uint64_t signalVal) {
        if (signalVal == 0U || timelineSemaphore == VK_NULL_HANDLE || graphicsQueue == VK_NULL_HANDLE) {
            return;
        }
        VkSemaphoreSubmitInfo sigInfo{
            VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
            timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
        VkSubmitInfo2 syncSubmit{};
        syncSubmit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
        syncSubmit.signalSemaphoreInfoCount = 1;
        syncSubmit.pSignalSemaphoreInfos = &sigInfo;
        if (vkQueueSubmit2(graphicsQueue, 1, &syncSubmit, VK_NULL_HANDLE) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub::signalTimelineEmpty: vkQueueSubmit2 failed");
        }
        lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
    }

    void GraphicsHub::Impl::stopGpuWorker() noexcept {
        {
            std::lock_guard lock(batchSyncMutex);
            workerStopRequested.store(true, std::memory_order_release);
        }
        batchSyncCv.notify_all();
        if (gpuWorkerThread.joinable()) {
            gpuWorkerThread.join();
        }
        batchQueue.clear();
    }

    void GraphicsHub::Impl::drainGpuWorker() {
        if (std::this_thread::get_id() == gpuWorkerThread.get_id()) {
            throw std::logic_error("GraphicsHub: cannot call blocking wait/readback from inside gpuWorkerThread callback");
        }
        std::unique_lock<std::mutex> lk(batchSyncMutex);
        const std::uint64_t targetBatch = nextBatchId;
        batchSyncCv.wait(lk, [&]() {
            return completedBatchId >= targetBatch || workerStopRequested.load(std::memory_order_acquire);
        });
        if (workerException) {
            std::exception_ptr err = workerException;
            workerException = nullptr;
            std::rethrow_exception(err);
        }
    }

    void GraphicsHub::Impl::waitTimelineCounter(std::uint64_t value) {
        if (value == 0 || timelineSemaphore == VK_NULL_HANDLE) {
            return;
        }
        VkSemaphoreWaitInfo waitInfo{};
        waitInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO;
        waitInfo.semaphoreCount = 1;
        waitInfo.pSemaphores = &timelineSemaphore;
        waitInfo.pValues = &value;
        if (vkWaitSemaphores(device, &waitInfo, UINT64_MAX) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub::waitTimeline: vkWaitSemaphores failed");
        }
    }

    void GraphicsHub::Impl::runGpuWorker() noexcept {
        for (;;) {
            SubmittedBatch batch{};
            {
                std::unique_lock lock(batchSyncMutex);
                batchSyncCv.wait(lock, [&] {
                    return workerStopRequested.load(std::memory_order_acquire) || !batchQueue.empty();
                });
                if (workerStopRequested.load(std::memory_order_acquire)) break;
                batch = std::move(batchQueue.front());
                batchQueue.pop_front();
            }
            batchSyncCv.notify_all();
            std::exception_ptr err;
            try {
                executeBatch(batch);
            } catch (...) {
                err = std::current_exception();
            }
            {
                std::lock_guard<std::mutex> lk(batchSyncMutex);
                if (err && !workerException) {
                    workerException = err;
                }
                completedBatchId = std::max(completedBatchId, batch.batchId);
            }
            batchSyncCv.notify_all();
        }
    }

    void GraphicsHub::Impl::cleanup() noexcept {
        stopGpuWorker();
        pendingTasks.clear();
        inFlightBatchTimelines.clear();
        if (ffmpegCtx) ffmpegCtx->drainAndStopWorkers();
        if (device != VK_NULL_HANDLE) {
            vkDeviceWaitIdle(device);
        }
        for (auto& ws : presentWindows) {
            if (ws.alive) {
                destroySwapchainResources(ws);
                if (ws.surface != VK_NULL_HANDLE && instance != VK_NULL_HANDLE) {
                    vkDestroySurfaceKHR(instance, ws.surface, nullptr);
                    ws.surface = VK_NULL_HANDLE;
                }
                if (ws.sdlWindow != nullptr) {
                    SDL_DestroyWindow(ws.sdlWindow);
                    ws.sdlWindow = nullptr;
                }
                ws = PresentWindowSlot{};
            }
        }
        presentWindows.clear();
        reclaimCompleted(true);
        if (grContext) {
            grContext->flushAndSubmit(GrSyncCpu::kYes);
            grContext->releaseResourcesAndAbandonContext();
            grContext.reset();
        }
        skiaAllocator.reset();

        if (allocator != VK_NULL_HANDLE) {
            for (auto& slot : images) {
                if (slot.alive) {
                    destroyImageSlot(slot);
                }
            }
            for (auto& slot : buffers) {
                if (slot.alive && slot.buffer != VK_NULL_HANDLE) {
                    detail::vma::destroyBuffer(allocator, slot.buffer, slot.allocation);
                    slot.alive = false;
                    slot.buffer = VK_NULL_HANDLE;
                    slot.allocation = VK_NULL_HANDLE;
                }
            }
            detail::vma::destroyAllocator(allocator);
            allocator = VK_NULL_HANDLE;
        }

        if (nv12Shader != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
            pfnDestroyShader(device, nv12Shader, nullptr);
            nv12Shader = VK_NULL_HANDLE;
        }
        auto destroyScShader = [&](VkShaderEXT& sh) {
            if (sh != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
                pfnDestroyShader(device, sh, nullptr);
                sh = VK_NULL_HANDLE;
            }
        };
        destroyScShader(vectorPointVert);
        destroyScShader(vectorPointFrag);
        destroyScShader(vectorLineVert);
        destroyScShader(vectorLineFrag);
        destroyScShader(vectorMeshVert);
        destroyScShader(vectorMeshFrag);
        destroyScShader(vectorPathFillVert);
        destroyScShader(vectorPathFillFrag);
        destroyScShader(vectorPathSample);
        if (vectorPathSampleLayout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, vectorPathSampleLayout, nullptr);
            vectorPathSampleLayout = VK_NULL_HANDLE;
        }
        for (auto& [_, pair] : customShaderCache) {
            destroyScShader(pair.vert);
            destroyScShader(pair.frag);
        }
        customShaderCache.clear();
        if (vectorPipeLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, vectorPipeLayout, nullptr);
            vectorPipeLayout = VK_NULL_HANDLE;
        }
        if (nv12DescPool != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(device, nv12DescPool, nullptr);
            nv12DescPool = VK_NULL_HANDLE;
        }
        if (nv12PipeLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, nv12PipeLayout, nullptr);
            nv12PipeLayout = VK_NULL_HANDLE;
        }
        if (nv12DescLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(device, nv12DescLayout, nullptr);
            nv12DescLayout = VK_NULL_HANDLE;
        }
        ffmpegCtx.reset();

        if (blendShader != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
            pfnDestroyShader(device, blendShader, nullptr);
            blendShader = VK_NULL_HANDLE;
        }
        for (auto& [_, cs] : customBlendShaderCache) {
            if (cs != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
                pfnDestroyShader(device, cs, nullptr);
            }
        }
        customBlendShaderCache.clear();
        if (blendDescPool != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(device, blendDescPool, nullptr);
            blendDescPool = VK_NULL_HANDLE;
        }
        if (blendPipeLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, blendPipeLayout, nullptr);
            blendPipeLayout = VK_NULL_HANDLE;
        }
        if (blendDescLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(device, blendDescLayout, nullptr);
            blendDescLayout = VK_NULL_HANDLE;
        }
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroySemaphore(device, timelineSemaphore, nullptr);
            timelineSemaphore = VK_NULL_HANDLE;
        }
        if (imguiInitialized) {
            if (device != VK_NULL_HANDLE) {
                vkDeviceWaitIdle(device);
            }
            ImGui_ImplVulkan_Shutdown();
            ImGui_ImplSDL3_Shutdown();
            ImGui::DestroyContext();
            imguiInitialized = false;
            imguiWindow = nullptr;
        }
        if (imguiRenderPass != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyRenderPass(device, imguiRenderPass, nullptr);
            imguiRenderPass = VK_NULL_HANDLE;
        }
        if (commandPool != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyCommandPool(device, commandPool, nullptr);
            commandPool = VK_NULL_HANDLE;
        }
        if (device != VK_NULL_HANDLE) {
            vkDestroyDevice(device, nullptr);
            device = VK_NULL_HANDLE;
        }
        if (debugMessenger != VK_NULL_HANDLE && instance != VK_NULL_HANDLE) {
            auto destroyMessenger = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(instance, "vkDestroyDebugUtilsMessengerEXT"));
            if (destroyMessenger != nullptr) {
                destroyMessenger(instance, debugMessenger, nullptr);
            }
            debugMessenger = VK_NULL_HANDLE;
        }
        if (instance != VK_NULL_HANDLE) {
            vkDestroyInstance(instance, nullptr);
            instance = VK_NULL_HANDLE;
        }
        if (sdlAudioStream != nullptr) {
            SDL_DestroyAudioStream(sdlAudioStream);
            sdlAudioStream = nullptr;
        }
        if (sdlAudioSubsysInitialized) {
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
            sdlAudioSubsysInitialized = false;
        }
        if (sdlInitialized) {
            SDL_Quit();
            sdlInitialized = false;
        }
    }

    void GraphicsHub::Impl::initBlendPipeline() {
        std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
        // binding 0: outImage (RWTexture2D)
        bindings[0].binding = 0;
        bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        bindings[0].descriptorCount = 1;
        bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        // binding 1: bgImage (Texture2D)
        bindings[1].binding = 1;
        bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        bindings[1].descriptorCount = 1;
        bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        // binding 2: layerTextures[16] (Texture2D[])
        bindings[2].binding = 2;
        bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        bindings[2].descriptorCount = 16;
        bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

        VkDescriptorSetLayoutCreateInfo dslInfo{};
        dslInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
        dslInfo.pBindings = bindings.data();
        if (vkCreateDescriptorSetLayout(device, &dslInfo, nullptr, &blendDescLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorSetLayout failed");
        }

        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pcRange.offset = 0;
        pcRange.size = 48; // 2x uint64_t BDA + 4x uint32_t + uint32_t + 2x float + pad

        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount = 1;
        plInfo.pSetLayouts = &blendDescLayout;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges = &pcRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &blendPipeLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreatePipelineLayout failed");
        }

        std::array<VkDescriptorPoolSize, 2> poolSizes{};
        poolSizes[0] = {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 256};
        poolSizes[1] = {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 256 * 17};
        VkDescriptorPoolCreateInfo dpInfo{};
        dpInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        dpInfo.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
        dpInfo.maxSets = 256;
        dpInfo.poolSizeCount = static_cast<std::uint32_t>(poolSizes.size());
        dpInfo.pPoolSizes = poolSizes.data();
        if (vkCreateDescriptorPool(device, &dpInfo, nullptr, &blendDescPool) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorPool failed");
        }

        blendShader = createOrLoadComputeShader(
            "image_blend",
            kImageBlendSpirv, sizeof(kImageBlendSpirv),
            blendDescLayout, pcRange,
            "GraphicsHub: vkCreateShadersEXT (SPIR-V) failed");
    }

    void GraphicsHub::Impl::initNv12Pipeline() {
        std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
        bindings[0].binding = 0;
        bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        bindings[0].descriptorCount = 1;
        bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        bindings[1].binding = 1;
        bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        bindings[1].descriptorCount = 1;
        bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        bindings[2].binding = 2;
        bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        bindings[2].descriptorCount = 1;
        bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

        VkDescriptorSetLayoutCreateInfo dslInfo{};
        dslInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
        dslInfo.pBindings = bindings.data();
        if (vkCreateDescriptorSetLayout(device, &dslInfo, nullptr, &nv12DescLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorSetLayout(nv12) failed");
        }

        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pcRange.offset = 0;
        pcRange.size = 8; // width, height

        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount = 1;
        plInfo.pSetLayouts = &nv12DescLayout;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges = &pcRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &nv12PipeLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreatePipelineLayout(nv12) failed");
        }

        std::array<VkDescriptorPoolSize, 2> poolSizes{};
        poolSizes[0].type = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        poolSizes[0].descriptorCount = 256;
        poolSizes[1].type = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        poolSizes[1].descriptorCount = 512;

        VkDescriptorPoolCreateInfo dpInfo{};
        dpInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        dpInfo.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
        dpInfo.maxSets = 256;
        dpInfo.poolSizeCount = static_cast<std::uint32_t>(poolSizes.size());
        dpInfo.pPoolSizes = poolSizes.data();
        if (vkCreateDescriptorPool(device, &dpInfo, nullptr, &nv12DescPool) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorPool(nv12) failed");
        }

        nv12Shader = createOrLoadComputeShader(
            "rgba_to_nv12",
            kRgbaToNv12Spirv, sizeof(kRgbaToNv12Spirv),
            nv12DescLayout, pcRange,
            "GraphicsHub: vkCreateShadersEXT (nv12 SPIR-V) failed");
    }

    void GraphicsHub::Impl::initVectorPipelines() {
        if (!shaderObjectEnabled || pfnCreateShaders == nullptr || device == VK_NULL_HANDLE) {
            return;
        }
        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        pcRange.offset = 0;
        pcRange.size = 256;

        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount = 0;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges = &pcRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &vectorPipeLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreatePipelineLayout (Vector) failed");
        }

        auto createLinkedPair = [&](std::string_view cachePrefix,
                                    const void* vCode, std::size_t vSize,
                                    const void* fCode, std::size_t fSize,
                                    VkShaderEXT& outVert, VkShaderEXT& outFrag) {
            stucanvas::reflect::ReflectHasher pairHasher;
            pairHasher.add(vSize);
            pairHasher.bytes(vCode, vSize);
            pairHasher.add(fSize);
            pairHasher.bytes(fCode, fSize);
            const std::uint64_t spirvHash = pairHasher.finish64();

            const std::filesystem::path binPath = makeShaderBinCachePath(cachePrefix, spirvHash);
            CustomShaderPair pair{};
            if (!tryLoadLinkedShaderPairFromBin(binPath, spirvHash, pcRange, pair)) {
                pair = createLinkedShaderPairFromSpirv(
                    vCode, vSize, fCode, fSize, pcRange,
                    "GraphicsHub: vkCreateShadersEXT (Vector graphics pair) failed");
                saveLinkedShaderPairToBin(binPath, spirvHash, pair);
            }
            outVert = pair.vert;
            outFrag = pair.frag;
        };

        createLinkedPair("vector_points",
                         kVectorSdfPointsVertSpirv, sizeof(kVectorSdfPointsVertSpirv),
                         kVectorSdfPointsFragSpirv, sizeof(kVectorSdfPointsFragSpirv),
                         vectorPointVert, vectorPointFrag);
        createLinkedPair("vector_lines",
                         kVectorSdfLinesVertSpirv, sizeof(kVectorSdfLinesVertSpirv),
                         kVectorSdfLinesFragSpirv, sizeof(kVectorSdfLinesFragSpirv),
                         vectorLineVert, vectorLineFrag);
        createLinkedPair("vector_mesh",
                         kVectorMeshVertSpirv, sizeof(kVectorMeshVertSpirv),
                         kVectorMeshFragSpirv, sizeof(kVectorMeshFragSpirv),
                         vectorMeshVert, vectorMeshFrag);
        createLinkedPair("vector_path_fill",
                         kVectorPathFillVertSpirv, sizeof(kVectorPathFillVertSpirv),
                         kVectorPathFillFragSpirv, sizeof(kVectorPathFillFragSpirv),
                         vectorPathFillVert, vectorPathFillFrag);
        const VkPushConstantRange sampleRange{VK_SHADER_STAGE_COMPUTE_BIT, 0, 32};
        plInfo.pPushConstantRanges = &sampleRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &vectorPathSampleLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: failed to create the path compute layout");
        }
        vectorPathSample = createOrLoadComputeShader("vector_path_sample", kVectorPathSampleSpirv,
            sizeof(kVectorPathSampleSpirv), VK_NULL_HANDLE, sampleRange, "GraphicsHub: failed to load the path compute shader");
    }

    GraphicsHub::Impl::ImageSlot& GraphicsHub::Impl::getImageSlot(const GpuImageHandle& handle) {
        std::lock_guard<std::mutex> lock(poolMutex);
        if (handle.slot == 0 || handle.slot > images.size() || !handle.owner) {
            throw std::runtime_error("GraphicsHub: invalid or reclaimed GpuImageHandle");
        }
        auto& slot = images[handle.slot - 1];
        if (!slot.alive || slot.inPool || slot.generation != handle.generation) {
            throw std::runtime_error("GraphicsHub: invalid or reclaimed GpuImageHandle");
        }
        return slot;
    }

    std::uint8_t GraphicsHub::Impl::clampMsaaSamples(std::uint8_t requested) const noexcept {
        const std::uint8_t norm =
            (requested >= 8U) ? 8U : ((requested >= 4U) ? 4U : ((requested >= 2U) ? 2U : 1U));
        if (norm >= 8U && (supportedMsaaMask & VK_SAMPLE_COUNT_8_BIT) != 0U) return 8U;
        if (norm >= 4U && (supportedMsaaMask & VK_SAMPLE_COUNT_4_BIT) != 0U) return 4U;
        if (norm >= 2U && (supportedMsaaMask & VK_SAMPLE_COUNT_2_BIT) != 0U) return 2U;
        return 1U;
    }

    std::uint8_t GraphicsHub::Impl::resolveMsaaSamples(std::uint8_t requested) const noexcept {
        const std::uint8_t want =
            (requested == 0U) ? defaultMsaaSamples.load(std::memory_order_relaxed) : requested;
        return clampMsaaSamples(want);
    }

    GpuImageHandle GraphicsHub::Impl::acquirePooledImage(std::uint32_t width,
                                        std::uint32_t height,
                                        std::uint8_t /*msaaSamples*/) {
        if (width == 0 || height == 0) {
            throw std::runtime_error("GraphicsHub: invalid image dimensions");
        }
        constexpr std::uint8_t normalizedMsaa = 1U;

        std::uint64_t completed = 0;
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        }

        {
            std::lock_guard<std::mutex> lock(poolMutex);
            for (std::size_t i = 0; i < images.size(); ++i) {
                auto& slot = images[i];
                if (slot.alive && slot.inPool && !slot.pendingWrite &&
                    !slot.isMsaaRenderTarget &&
                    slot.width == width && slot.height == height &&
                    slot.msaaSamples == normalizedMsaa &&
                    slot.lastSignalVal <= completed) {
                    slot.inPool = false;
                    slot.pendingWrite = true;
                    slot.lastUsedEpoch = currentEpoch;
                    slot.generation = std::max<std::uint32_t>(1U, slot.generation + 1U);
                    slot.rawLinearRgba32f.clear();
                    return makeImageHandle(i, slot.generation);
                }
            }
        }

        VkImageCreateInfo imgInfo{};
        imgInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        imgInfo.imageType = VK_IMAGE_TYPE_2D;
        imgInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
        imgInfo.extent = {width, height, 1};
        imgInfo.mipLevels = 1;
        imgInfo.arrayLayers = 1;
        imgInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        imgInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imgInfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                        VK_IMAGE_USAGE_SAMPLED_BIT |
                        VK_IMAGE_USAGE_STORAGE_BIT |
                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                        VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        VkImage image = VK_NULL_HANDLE;
        void* allocation = nullptr;
        if (detail::vma::createImage(allocator, &imgInfo, &image, &allocation) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vmaCreateImage failed");
        }

        std::lock_guard<std::mutex> lock(poolMutex);
        for (std::size_t i = 0; i < images.size(); ++i) {
            if (!images[i].alive) {
                const std::uint32_t nextGen = std::max<std::uint32_t>(1U, images[i].generation + 1U);
                ImageSlot slot{};
                slot.alive = true;
                slot.inPool = false;
                slot.pendingWrite = true;
                slot.generation = nextGen;
                slot.width = width;
                slot.height = height;
                slot.msaaSamples = normalizedMsaa;
                slot.image = image;
                slot.allocation = allocation;
                slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
                slot.lastUsedEpoch = currentEpoch;
                images[i] = slot;
                return makeImageHandle(i, nextGen);
            }
        }
        ImageSlot slot{};
        slot.alive = true;
        slot.inPool = false;
        slot.pendingWrite = true;
        slot.generation = 1U;
        slot.width = width;
        slot.height = height;
        slot.msaaSamples = normalizedMsaa;
        slot.image = image;
        slot.allocation = allocation;
        slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
        slot.lastUsedEpoch = currentEpoch;
        images.push_back(slot);
        return makeImageHandle(images.size() - 1, slot.generation);
    }

    GpuImageHandle GraphicsHub::Impl::acquirePooledMsaaImage(std::uint32_t width,
                                                             std::uint32_t height,
                                                             std::uint8_t msaaSamples,
                                                             bool withDepth) {
        if (width == 0 || height == 0) {
            throw std::runtime_error("GraphicsHub: invalid MSAA image dimensions");
        }
        const std::uint8_t clampedMsaa = clampMsaaSamples(msaaSamples);
        const VkSampleCountFlagBits vkSamples = toVkSampleCount(clampedMsaa);

        std::uint64_t completed = 0;
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        }

        {
            std::lock_guard<std::mutex> lock(poolMutex);
            for (std::size_t i = 0; i < images.size(); ++i) {
                auto& slot = images[i];
                if (slot.alive && slot.inPool && !slot.pendingWrite &&
                    slot.isMsaaRenderTarget &&
                    slot.width == width && slot.height == height &&
                    slot.msaaSamples == clampedMsaa &&
                    ((slot.depthImage != VK_NULL_HANDLE) == withDepth) &&
                    slot.lastSignalVal <= completed) {
                    slot.inPool = false;
                    slot.pendingWrite = true;
                    slot.lastUsedEpoch = currentEpoch;
                    slot.generation = std::max<std::uint32_t>(1U, slot.generation + 1U);
                    return makeImageHandle(i, slot.generation);
                }
            }
        }

        VkImageCreateInfo imgInfo{};
        imgInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        imgInfo.imageType = VK_IMAGE_TYPE_2D;
        imgInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
        imgInfo.extent = {width, height, 1};
        imgInfo.mipLevels = 1;
        imgInfo.arrayLayers = 1;
        imgInfo.samples = vkSamples;
        imgInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imgInfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                        VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        VkImage image = VK_NULL_HANDLE;
        void* allocation = nullptr;
        if (detail::vma::createImage(allocator, &imgInfo, &image, &allocation) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vmaCreateImage(MSAA color) failed");
        }

        VkImage depthImage = VK_NULL_HANDLE;
        void* depthAllocation = nullptr;
        if (withDepth) {
            VkImageCreateInfo depthInfo{};
            depthInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
            depthInfo.imageType = VK_IMAGE_TYPE_2D;
            depthInfo.format = VK_FORMAT_D32_SFLOAT;
            depthInfo.extent = {width, height, 1};
            depthInfo.mipLevels = 1;
            depthInfo.arrayLayers = 1;
            depthInfo.samples = vkSamples;
            depthInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
            depthInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
            depthInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
            depthInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            if (detail::vma::createImage(allocator, &depthInfo, &depthImage, &depthAllocation) != VK_SUCCESS) {
                detail::vma::destroyImage(allocator, image, allocation);
                throw std::runtime_error("GraphicsHub: vmaCreateImage(MSAA depth) failed");
            }
        }

        std::lock_guard<std::mutex> lock(poolMutex);
        for (std::size_t i = 0; i < images.size(); ++i) {
            if (!images[i].alive) {
                const std::uint32_t nextGen = std::max<std::uint32_t>(1U, images[i].generation + 1U);
                ImageSlot slot{};
                slot.alive = true;
                slot.inPool = false;
                slot.pendingWrite = true;
                slot.generation = nextGen;
                slot.width = width;
                slot.height = height;
                slot.msaaSamples = clampedMsaa;
                slot.isMsaaRenderTarget = true;
                slot.image = image;
                slot.allocation = allocation;
                slot.depthImage = depthImage;
                slot.depthAllocation = depthAllocation;
                slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
                slot.lastUsedEpoch = currentEpoch;
                images[i] = slot;
                return makeImageHandle(i, nextGen);
            }
        }
        ImageSlot slot{};
        slot.alive = true;
        slot.inPool = false;
        slot.pendingWrite = true;
        slot.generation = 1U;
        slot.width = width;
        slot.height = height;
        slot.msaaSamples = clampedMsaa;
        slot.isMsaaRenderTarget = true;
        slot.image = image;
        slot.allocation = allocation;
        slot.depthImage = depthImage;
        slot.depthAllocation = depthAllocation;
        slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
        slot.lastUsedEpoch = currentEpoch;
        images.push_back(slot);
        return makeImageHandle(images.size() - 1, slot.generation);
    }

    GpuImageHandle GraphicsHub::Impl::acquireExternalVortexImage(std::uint32_t width, std::uint32_t height) {
        if (!externalInteropEnabled) {
            return acquirePooledImage(width, height, 1);
        }
        std::uint64_t completed = 0;
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        }
        {
            std::lock_guard<std::mutex> lock(poolMutex);
            for (std::size_t i = 0; i < images.size(); ++i) {
                auto& slot = images[i];
                if (slot.alive && slot.inPool && !slot.pendingWrite &&
                    slot.dedicatedMemory != VK_NULL_HANDLE && slot.exportedMemoryFd >= 0 &&
                    slot.width == width && slot.height == height &&
                    slot.lastSignalVal <= completed) {
                    slot.inPool = false;
                    slot.pendingWrite = true;
                    slot.lastUsedEpoch = currentEpoch;
                    slot.generation = std::max<std::uint32_t>(1U, slot.generation + 1U);
                    slot.rawLinearRgba32f.clear();
                    return makeImageHandle(i, slot.generation);
                }
            }
        }

        VkExternalMemoryImageCreateInfo extImgInfo{};
        extImgInfo.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
        extImgInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

        VkImageCreateInfo imgInfo{};
        imgInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        imgInfo.pNext = &extImgInfo;
        imgInfo.imageType = VK_IMAGE_TYPE_2D;
        imgInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
        imgInfo.extent = {width, height, 1};
        imgInfo.mipLevels = 1;
        imgInfo.arrayLayers = 1;
        imgInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        imgInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imgInfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                        VK_IMAGE_USAGE_SAMPLED_BIT |
                        VK_IMAGE_USAGE_STORAGE_BIT |
                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                        VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        VkImage image = VK_NULL_HANDLE;
        if (vkCreateImage(device, &imgInfo, nullptr, &image) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateImage(external) failed");
        }

        VkMemoryRequirements memReq{};
        vkGetImageMemoryRequirements(device, image, &memReq);

        VkPhysicalDeviceMemoryProperties memProps{};
        vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProps);
        std::uint32_t memTypeIdx = UINT32_MAX;
        for (std::uint32_t i = 0; i < memProps.memoryTypeCount; ++i) {
            if ((memReq.memoryTypeBits & (1U << i)) != 0U &&
                (memProps.memoryTypes[i].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) != 0U) {
                memTypeIdx = i;
                break;
            }
        }
        if (memTypeIdx == UINT32_MAX) {
            vkDestroyImage(device, image, nullptr);
            throw std::runtime_error("GraphicsHub: no device-local memory type for external VkImage");
        }

        VkExportMemoryAllocateInfo exportAllocInfo{};
        exportAllocInfo.sType = VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO;
        exportAllocInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

        VkMemoryDedicatedAllocateInfo dedicatedAllocInfo{};
        dedicatedAllocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
        dedicatedAllocInfo.pNext = &exportAllocInfo;
        dedicatedAllocInfo.image = image;

        VkMemoryAllocateInfo allocInfo{};
        allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocInfo.pNext = &dedicatedAllocInfo;
        allocInfo.allocationSize = memReq.size;
        allocInfo.memoryTypeIndex = memTypeIdx;

        VkDeviceMemory mem = VK_NULL_HANDLE;
        if (vkAllocateMemory(device, &allocInfo, nullptr, &mem) != VK_SUCCESS ||
            vkBindImageMemory(device, image, mem, 0) != VK_SUCCESS) {
            if (mem != VK_NULL_HANDLE) vkFreeMemory(device, mem, nullptr);
            vkDestroyImage(device, image, nullptr);
            throw std::runtime_error("GraphicsHub: vkAllocateMemory/Bind(external) failed");
        }

        int memFd = -1;
        VkMemoryGetFdInfoKHR fdInfo{};
        fdInfo.sType = VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR;
        fdInfo.memory = mem;
        fdInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        if (pfnGetMemoryFdKHR(device, &fdInfo, &memFd) != VK_SUCCESS || memFd < 0) {
            vkDestroyImage(device, image, nullptr);
            vkFreeMemory(device, mem, nullptr);
            throw std::runtime_error("GraphicsHub: vkGetMemoryFdKHR failed");
        }

        VkExportSemaphoreCreateInfo exportSemInfo{};
        exportSemInfo.sType = VK_STRUCTURE_TYPE_EXPORT_SEMAPHORE_CREATE_INFO;
        exportSemInfo.handleTypes = VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_FD_BIT;
        VkSemaphoreCreateInfo semInfo{};
        semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        semInfo.pNext = &exportSemInfo;
        VkSemaphore doneSem = VK_NULL_HANDLE;
        int doneSemFd = -1;
        VkSemaphoreGetFdInfoKHR semFdInfo{};
        semFdInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_GET_FD_INFO_KHR;
        semFdInfo.handleType = VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_FD_BIT;
        if (vkCreateSemaphore(device, &semInfo, nullptr, &doneSem) != VK_SUCCESS ||
            (semFdInfo.semaphore = doneSem, pfnGetSemaphoreFdKHR(device, &semFdInfo, &doneSemFd) != VK_SUCCESS) ||
            doneSemFd < 0) {
            if (doneSem != VK_NULL_HANDLE) vkDestroySemaphore(device, doneSem, nullptr);
            ::close(memFd);
            vkDestroyImage(device, image, nullptr);
            vkFreeMemory(device, mem, nullptr);
            throw std::runtime_error("GraphicsHub: exportable VkSemaphore creation failed");
        }

        std::lock_guard<std::mutex> lock(poolMutex);
        for (std::size_t i = 0; i < images.size(); ++i) {
            if (!images[i].alive) {
                const std::uint32_t nextGen = std::max<std::uint32_t>(1U, images[i].generation + 1U);
                ImageSlot slot{};
                slot.alive = true;
                slot.inPool = false;
                slot.pendingWrite = true;
                slot.generation = nextGen;
                slot.width = width;
                slot.height = height;
                slot.msaaSamples = 1;
                slot.image = image;
                slot.dedicatedMemory = mem;
                slot.allocationSize = memReq.size;
                slot.exportedMemoryFd = memFd;
                slot.vortexDoneSem = doneSem;
                slot.vortexDoneSemFd = doneSemFd;
                slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
                slot.lastUsedEpoch = currentEpoch;
                images[i] = slot;
                return makeImageHandle(i, nextGen);
            }
        }
        ImageSlot slot{};
        slot.alive = true;
        slot.inPool = false;
        slot.pendingWrite = true;
        slot.generation = 1U;
        slot.width = width;
        slot.height = height;
        slot.msaaSamples = 1;
        slot.image = image;
        slot.dedicatedMemory = mem;
        slot.allocationSize = memReq.size;
        slot.exportedMemoryFd = memFd;
        slot.vortexDoneSem = doneSem;
        slot.vortexDoneSemFd = doneSemFd;
        slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
        slot.lastUsedEpoch = currentEpoch;
        images.push_back(slot);
        return makeImageHandle(images.size() - 1, slot.generation);
    }

    GraphicsHub::Impl::PresentWindowSlot& GraphicsHub::Impl::getPresentWindowSlot(PresentWindowHandle handle) {
        if (handle.windowId == 0 || handle.windowId > presentWindows.size() ||
            !presentWindows[handle.windowId - 1].alive) {
            throw std::runtime_error("GraphicsHub: invalid PresentWindowHandle");
        }
        return presentWindows[handle.windowId - 1];
    }

    void GraphicsHub::Impl::destroySwapchainResources(PresentWindowSlot& ws) noexcept {
        for (VkSemaphore sem : ws.imageAvailableSems) {
            if (sem != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
                vkDestroySemaphore(device, sem, nullptr);
            }
        }
        ws.imageAvailableSems.clear();
        for (VkSemaphore sem : ws.renderFinishedSems) {
            if (sem != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
                vkDestroySemaphore(device, sem, nullptr);
            }
        }
        ws.renderFinishedSems.clear();
        ws.syncSlotTimelines.clear();
        ws.swapchainImages.clear();
        if (ws.swapchain != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroySwapchainKHR(device, ws.swapchain, nullptr);
            ws.swapchain = VK_NULL_HANDLE;
        }
        ws.swapchainExtent = {0, 0};
    }

    void GraphicsHub::Impl::createSwapchainResources(PresentWindowSlot& ws) {
        destroySwapchainResources(ws);
        if (ws.surface == VK_NULL_HANDLE || ws.sdlWindow == nullptr) {
            return;
        }

        VkSurfaceCapabilitiesKHR caps{};
        if (vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physicalDevice, ws.surface, &caps) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkGetPhysicalDeviceSurfaceCapabilitiesKHR failed");
        }

        VkExtent2D extent = caps.currentExtent;
        if (extent.width == UINT32_MAX || extent.height == UINT32_MAX) {
            int pixW = 0;
            int pixH = 0;
            SDL_GetWindowSizeInPixels(ws.sdlWindow, &pixW, &pixH);
            extent.width = std::clamp(
                static_cast<std::uint32_t>(std::max(0, pixW)),
                caps.minImageExtent.width,
                caps.maxImageExtent.width);
            extent.height = std::clamp(
                static_cast<std::uint32_t>(std::max(0, pixH)),
                caps.minImageExtent.height,
                caps.maxImageExtent.height);
        }
        if (extent.width == 0 || extent.height == 0) {
            // Minimized window; defer swapchain creation until non-zero extent.
            return;
        }

        std::uint32_t fmtCount = 0;
        vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice, ws.surface, &fmtCount, nullptr);
        std::vector<VkSurfaceFormatKHR> formats(fmtCount);
        if (fmtCount > 0) {
            vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice, ws.surface, &fmtCount, formats.data());
        }
        if (formats.empty()) {
            throw std::runtime_error("GraphicsHub: no Vulkan surface formats available");
        }
        VkSurfaceFormatKHR chosenFmt = formats[0];
        for (const auto& f : formats) {
            if ((f.format == VK_FORMAT_B8G8R8A8_UNORM || f.format == VK_FORMAT_R8G8B8A8_UNORM) &&
                f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
                chosenFmt = f;
                break;
            }
        }

        std::uint32_t pmCount = 0;
        vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice, ws.surface, &pmCount, nullptr);
        std::vector<VkPresentModeKHR> modes(pmCount);
        if (pmCount > 0) {
            vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice, ws.surface, &pmCount, modes.data());
        }
        VkPresentModeKHR chosenMode = VK_PRESENT_MODE_FIFO_KHR;
        VkPresentModeKHR desiredMode = VK_PRESENT_MODE_FIFO_KHR;
        if (ws.presentMode == WindowPresentMode::Mailbox) {
            desiredMode = VK_PRESENT_MODE_MAILBOX_KHR;
        } else if (ws.presentMode == WindowPresentMode::Immediate) {
            desiredMode = VK_PRESENT_MODE_IMMEDIATE_KHR;
        }
        for (VkPresentModeKHR m : modes) {
            if (m == desiredMode) {
                chosenMode = m;
                break;
            }
        }

        std::uint32_t imgCount = caps.minImageCount + 1U;
        if (caps.maxImageCount > 0 && imgCount > caps.maxImageCount) {
            imgCount = caps.maxImageCount;
        }

        VkCompositeAlphaFlagBitsKHR compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
        const std::array<VkCompositeAlphaFlagBitsKHR, 4> alphaCandidates = {
            VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR,
            VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR};
        for (auto cand : alphaCandidates) {
            if ((caps.supportedCompositeAlpha & cand) != 0) {
                compositeAlpha = cand;
                break;
            }
        }

        VkSwapchainCreateInfoKHR scInfo{};
        scInfo.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
        scInfo.surface = ws.surface;
        scInfo.minImageCount = imgCount;
        scInfo.imageFormat = chosenFmt.format;
        scInfo.imageColorSpace = chosenFmt.colorSpace;
        scInfo.imageExtent = extent;
        scInfo.imageArrayLayers = 1;
        scInfo.imageUsage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
        scInfo.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
        scInfo.preTransform = caps.currentTransform;
        scInfo.compositeAlpha = compositeAlpha;
        scInfo.presentMode = chosenMode;
        scInfo.clipped = VK_TRUE;
        scInfo.oldSwapchain = VK_NULL_HANDLE;

        if (vkCreateSwapchainKHR(device, &scInfo, nullptr, &ws.swapchain) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateSwapchainKHR failed");
        }
        ws.swapchainFormat = chosenFmt.format;
        ws.swapchainExtent = extent;

        std::uint32_t actualImgCount = 0;
        vkGetSwapchainImagesKHR(device, ws.swapchain, &actualImgCount, nullptr);
        ws.swapchainImages.resize(actualImgCount);
        if (actualImgCount > 0) {
            vkGetSwapchainImagesKHR(device, ws.swapchain, &actualImgCount, ws.swapchainImages.data());
        }

        const std::size_t availSemCount = std::max<std::size_t>(2U, ws.swapchainImages.size());
        ws.imageAvailableSems.resize(availSemCount, VK_NULL_HANDLE);
        ws.syncSlotTimelines.assign(availSemCount, 0);
        ws.renderFinishedSems.resize(ws.swapchainImages.size(), VK_NULL_HANDLE);

        VkSemaphoreCreateInfo semInfo{};
        semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        for (VkSemaphore& sem : ws.imageAvailableSems) {
            if (vkCreateSemaphore(device, &semInfo, nullptr, &sem) != VK_SUCCESS) {
                destroySwapchainResources(ws);
                throw std::runtime_error("GraphicsHub: vkCreateSemaphore(imageAvailable) failed");
            }
        }
        for (VkSemaphore& sem : ws.renderFinishedSems) {
            if (vkCreateSemaphore(device, &semInfo, nullptr, &sem) != VK_SUCCESS) {
                destroySwapchainResources(ws);
                throw std::runtime_error("GraphicsHub: vkCreateSemaphore(renderFinished) failed");
            }
        }
        ws.frameSyncIndex = 0;
    }

    sk_sp<SkSurface> GraphicsHub::Impl::wrapImageSurface(ImageSlot& slot) {
        GrVkImageInfo info{};
        info.fImage = slot.image;
        info.fImageTiling = VK_IMAGE_TILING_OPTIMAL;
        info.fImageLayout = slot.layout;
        info.fFormat = VK_FORMAT_R8G8B8A8_UNORM;
        info.fImageUsageFlags = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                                VK_IMAGE_USAGE_SAMPLED_BIT |
                                VK_IMAGE_USAGE_STORAGE_BIT |
                                VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        info.fSampleCount = 1;
        info.fLevelCount = 1;
        info.fCurrentQueueFamily = graphicsQueueFamily;

        GrBackendTexture backendTex = GrBackendTextures::MakeVk(
            static_cast<int>(slot.width),
            static_cast<int>(slot.height),
            info);
        return SkSurfaces::WrapBackendTexture(
            grContext.get(),
            backendTex,
            kTopLeft_GrSurfaceOrigin,
            slot.msaaSamples > 1 ? static_cast<int>(slot.msaaSamples) : 0,
            kRGBA_8888_SkColorType,
            SkColorSpace::MakeSRGB(),
            nullptr);
    }

    void GraphicsHub::Impl::syncImageLayoutFromSurface(ImageSlot& slot, SkSurface* surface) {
        GrBackendTexture backendTex = SkSurfaces::GetBackendTexture(
            surface, SkSurface::BackendHandleAccess::kFlushRead);
        GrVkImageInfo updated{};
        if (GrBackendTextures::GetVkImageInfo(backendTex, &updated)) {
            slot.layout = updated.fImageLayout;
        }
    }


} // namespace stucanvas::graphics
