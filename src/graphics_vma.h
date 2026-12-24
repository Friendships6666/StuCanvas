#pragma once

#include <vulkan/vulkan.h>

#include <cstdint>

namespace stucanvas::graphics::detail::vma {

enum class BufferAllocKind : int {
    GpuOnly = 0,
    CpuWritesGpuReads = 1,
    TransfersFromCpuToGpu = 2,
    TransfersFromGpuToCpu = 3
};

VkResult createAllocator(std::uint32_t vulkanApiVersion,
                         VkPhysicalDevice physicalDevice,
                         VkDevice device,
                         VkInstance instance,
                         void** outAllocator);
void destroyAllocator(void* allocator);

VkResult createImage(void* allocator,
                     const VkImageCreateInfo* imageCreateInfo,
                     VkImage* image,
                     void** outAllocation);
void destroyImage(void* allocator, VkImage image, void* allocation);

VkResult createBuffer(void* allocator,
                      const VkBufferCreateInfo* bufferCreateInfo,
                      bool hostVisible,
                      VkBuffer* buffer,
                      void** outAllocation);
void destroyBuffer(void* allocator, VkBuffer buffer, void* allocation);

VkResult allocateMemoryForImage(void* allocator,
                                VkImage image,
                                bool dedicated,
                                bool lazy,
                                void** outAllocation);
VkResult allocateMemoryForBuffer(void* allocator,
                                 VkBuffer buffer,
                                 BufferAllocKind usageKind,
                                 bool dedicated,
                                 bool persistentlyMapped,
                                 void** outAllocation);
void getAllocationInfo(void* allocator,
                       void* allocation,
                       VkDeviceMemory* outDeviceMemory,
                       VkDeviceSize* outOffset,
                       VkDeviceSize* outSize,
                       VkMemoryPropertyFlags* outFlags);
VkResult mapMemory(void* allocator, void* allocation, void** data);
void unmapMemory(void* allocator, void* allocation);
VkResult flushAllocation(void* allocator, void* allocation, VkDeviceSize offset, VkDeviceSize size);
VkResult invalidateAllocation(void* allocator, void* allocation, VkDeviceSize offset, VkDeviceSize size);
void freeMemory(void* allocator, void* allocation);
void calculateStatistics(void* allocator,
                         std::uint64_t* outBlockBytes,
                         std::uint64_t* outAllocationBytes,
                         std::uint64_t* outAllocationCount);

} // namespace stucanvas::graphics::detail::vma
