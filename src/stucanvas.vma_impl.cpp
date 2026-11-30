#include "stucanvas.vma_impl.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cassert>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <shared_mutex>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace {
#define VMA_CALL_PRE static
#define VMA_STATIC_VULKAN_FUNCTIONS 1
#define VMA_DYNAMIC_VULKAN_FUNCTIONS 0
#define VMA_IMPLEMENTATION
#include <vk_mem_alloc.h>
} // namespace

namespace stucanvas::graphics::vma_bridge {

VkResult createAllocator(std::uint32_t vulkanApiVersion,
                         VkPhysicalDevice physicalDevice,
                         VkDevice device,
                         VkInstance instance,
                         void** outAllocator) {
    VmaVulkanFunctions vmaFuncs{};
    vmaFuncs.vkGetInstanceProcAddr = &vkGetInstanceProcAddr;
    vmaFuncs.vkGetDeviceProcAddr = &vkGetDeviceProcAddr;

    VmaAllocatorCreateInfo allocInfo{};
    allocInfo.flags = VMA_ALLOCATOR_CREATE_BUFFER_DEVICE_ADDRESS_BIT;
    allocInfo.vulkanApiVersion = vulkanApiVersion;
    allocInfo.physicalDevice = physicalDevice;
    allocInfo.device = device;
    allocInfo.instance = instance;
    allocInfo.pVulkanFunctions = &vmaFuncs;

    VmaAllocator alloc = VK_NULL_HANDLE;
    const VkResult res = vmaCreateAllocator(&allocInfo, &alloc);
    *outAllocator = alloc;
    return res;
}

void destroyAllocator(void* allocator) {
    vmaDestroyAllocator(static_cast<VmaAllocator>(allocator));
}

VkResult createImage(void* allocator,
                     const VkImageCreateInfo* imageCreateInfo,
                     VkImage* image,
                     void** outAllocation) {
    VmaAllocationCreateInfo allocInfo{};
    allocInfo.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
    VmaAllocation allocation = VK_NULL_HANDLE;
    const VkResult res = vmaCreateImage(
        static_cast<VmaAllocator>(allocator), imageCreateInfo, &allocInfo, image, &allocation, nullptr);
    *outAllocation = allocation;
    return res;
}

void destroyImage(void* allocator, VkImage image, void* allocation) {
    vmaDestroyImage(
        static_cast<VmaAllocator>(allocator), image, static_cast<VmaAllocation>(allocation));
}

VkResult createBuffer(void* allocator,
                      const VkBufferCreateInfo* bufferCreateInfo,
                      bool hostVisible,
                      VkBuffer* buffer,
                      void** outAllocation) {
    VmaAllocationCreateInfo allocInfo{};
    allocInfo.usage = VMA_MEMORY_USAGE_AUTO;
    if (hostVisible) {
        allocInfo.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_SEQUENTIAL_WRITE_BIT |
                          VMA_ALLOCATION_CREATE_MAPPED_BIT;
    }
    VmaAllocation allocation = VK_NULL_HANDLE;
    const VkResult res = vmaCreateBuffer(
        static_cast<VmaAllocator>(allocator), bufferCreateInfo, &allocInfo, buffer, &allocation, nullptr);
    *outAllocation = allocation;
    return res;
}

void destroyBuffer(void* allocator, VkBuffer buffer, void* allocation) {
    vmaDestroyBuffer(
        static_cast<VmaAllocator>(allocator), buffer, static_cast<VmaAllocation>(allocation));
}

VkResult allocateMemoryForImage(void* allocator,
                                VkImage image,
                                bool dedicated,
                                bool lazy,
                                void** outAllocation) {
    VmaAllocationCreateInfo createInfo{};
    createInfo.usage = VMA_MEMORY_USAGE_GPU_ONLY;
    if (dedicated) {
        createInfo.flags |= VMA_ALLOCATION_CREATE_DEDICATED_MEMORY_BIT;
    }
    if (lazy) {
        createInfo.preferredFlags |= VK_MEMORY_PROPERTY_LAZILY_ALLOCATED_BIT;
    }
    VmaAllocation allocation = VK_NULL_HANDLE;
    const VkResult res = vmaAllocateMemoryForImage(
        static_cast<VmaAllocator>(allocator), image, &createInfo, &allocation, nullptr);
    *outAllocation = allocation;
    return res;
}

VkResult allocateMemoryForBuffer(void* allocator,
                                 VkBuffer buffer,
                                 BufferAllocKind usageKind,
                                 bool dedicated,
                                 bool persistentlyMapped,
                                 void** outAllocation) {
    VmaAllocationCreateInfo createInfo{};
    switch (usageKind) {
        case BufferAllocKind::GpuOnly:
            createInfo.usage = VMA_MEMORY_USAGE_GPU_ONLY;
            break;
        case BufferAllocKind::CpuWritesGpuReads:
            createInfo.usage = VMA_MEMORY_USAGE_CPU_TO_GPU;
            break;
        case BufferAllocKind::TransfersFromCpuToGpu:
            createInfo.usage = VMA_MEMORY_USAGE_CPU_ONLY;
            break;
        case BufferAllocKind::TransfersFromGpuToCpu:
            createInfo.usage = VMA_MEMORY_USAGE_GPU_TO_CPU;
            break;
    }
    if (dedicated) {
        createInfo.flags |= VMA_ALLOCATION_CREATE_DEDICATED_MEMORY_BIT;
    }
    if (persistentlyMapped) {
        createInfo.flags |= VMA_ALLOCATION_CREATE_MAPPED_BIT;
    }
    VmaAllocation allocation = VK_NULL_HANDLE;
    const VkResult res = vmaAllocateMemoryForBuffer(
        static_cast<VmaAllocator>(allocator), buffer, &createInfo, &allocation, nullptr);
    *outAllocation = allocation;
    return res;
}

void getAllocationInfo(void* allocator,
                       void* allocation,
                       VkDeviceMemory* outDeviceMemory,
                       VkDeviceSize* outOffset,
                       VkDeviceSize* outSize,
                       VkMemoryPropertyFlags* outFlags) {
    auto* vmaAlloc = static_cast<VmaAllocator>(allocator);
    auto* vmaMem = static_cast<VmaAllocation>(allocation);
    VmaAllocationInfo vmaInfo{};
    vmaGetAllocationInfo(vmaAlloc, vmaMem, &vmaInfo);
    VkMemoryPropertyFlags memFlags = 0;
    vmaGetAllocationMemoryProperties(vmaAlloc, vmaMem, &memFlags);
    *outDeviceMemory = vmaInfo.deviceMemory;
    *outOffset = vmaInfo.offset;
    *outSize = vmaInfo.size;
    *outFlags = memFlags;
}

VkResult mapMemory(void* allocator, void* allocation, void** data) {
    return vmaMapMemory(static_cast<VmaAllocator>(allocator), static_cast<VmaAllocation>(allocation), data);
}

void unmapMemory(void* allocator, void* allocation) {
    vmaUnmapMemory(static_cast<VmaAllocator>(allocator), static_cast<VmaAllocation>(allocation));
}

VkResult flushAllocation(void* allocator, void* allocation, VkDeviceSize offset, VkDeviceSize size) {
    return vmaFlushAllocation(
        static_cast<VmaAllocator>(allocator), static_cast<VmaAllocation>(allocation), offset, size);
}

VkResult invalidateAllocation(void* allocator, void* allocation, VkDeviceSize offset, VkDeviceSize size) {
    return vmaInvalidateAllocation(
        static_cast<VmaAllocator>(allocator), static_cast<VmaAllocation>(allocation), offset, size);
}

void freeMemory(void* allocator, void* allocation) {
    vmaFreeMemory(static_cast<VmaAllocator>(allocator), static_cast<VmaAllocation>(allocation));
}

void calculateStatistics(void* allocator,
                         std::uint64_t* outBlockBytes,
                         std::uint64_t* outAllocationBytes,
                         std::uint64_t* outAllocationCount) {
    VmaTotalStatistics stats{};
    vmaCalculateStatistics(static_cast<VmaAllocator>(allocator), &stats);
    *outBlockBytes = stats.total.statistics.blockBytes;
    *outAllocationBytes = stats.total.statistics.allocationBytes;
    *outAllocationCount = stats.total.statistics.allocationCount;
}

} // namespace stucanvas::graphics::vma_bridge
