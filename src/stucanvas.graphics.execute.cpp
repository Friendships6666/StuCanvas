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
#include "include/gpu/vk/VulkanMutableTextureState.h"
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

void GraphicsHub::Impl::executeBatch(SubmittedBatch& batch) {
    reclaimCompleted(false);
    const std::uint64_t batchStartSignal = lastSubmittedSignal;
    auto& tasks = batch.tasks;

    auto throttleRetireQueue = [&]() {
        if (retireQueue.size() >= 64U) {
            reclaimCompleted(false);
        }
        while (retireQueue.size() >= 64U) {
            const std::uint64_t oldestSig = retireQueue.front().signalValue;
            if (oldestSig > 0) {
                waitTimelineCounter(oldestSig);
            }
            reclaimCompleted(false);
            if (oldestSig == 0) {
                break;
            }
        }
    };

    auto stampSignal = [&](ImageSlot& s, std::uint64_t sig) {
        std::lock_guard<std::mutex> lock(poolMutex);
        s.lastSignalVal = std::max(s.lastSignalVal, sig);
        s.lastUsedEpoch = batch.epoch;
    };

    for (auto& task : tasks) {
        {
            std::lock_guard<std::mutex> lock(poolMutex);
            if (task.target.slot != 0 && task.target.slot <= images.size()) {
                auto& ts = images[task.target.slot - 1];
                if (ts.alive) {
                    ts.pendingWrite = false;
                    ts.lastUsedEpoch = batch.epoch;
                }
            }
            if (task.background.slot != 0 && task.background.slot <= images.size()) {
                auto& bs = images[task.background.slot - 1];
                if (bs.alive) {
                    bs.lastUsedEpoch = batch.epoch;
                }
            }
            for (const auto& bl : task.blendLayers) {
                if (bl.image.slot != 0 && bl.image.slot <= images.size()) {
                    auto& ls = images[bl.image.slot - 1];
                    if (ls.alive) {
                        ls.lastUsedEpoch = batch.epoch;
                    }
                }
                if (bl.maskImage.slot != 0 && bl.maskImage.slot <= images.size()) {
                    auto& ms = images[bl.maskImage.slot - 1];
                    if (ms.alive) {
                        ms.lastUsedEpoch = batch.epoch;
                    }
                }
            }
        }
        switch (task.kind) {
            case Impl::PendingTask::Kind::RenderSvgX: {
                auto& slot = getImageSlot(task.target);
                const std::uint8_t skiaMax = static_cast<std::uint8_t>(
                    std::max(1, grContext->maxSurfaceSampleCountForColorType(kRGBA_8888_SkColorType)));
                const std::uint8_t effectiveMsaa = clampMsaaSamples(std::min<std::uint8_t>(task.msaaSamples, skiaMax));

                auto drawSvgXToCanvas = [&](SkCanvas* canvas) {
                    canvas->clear(SK_ColorTRANSPARENT);
                    canvas->save();
                    if (task.hasSvgPerspective) {
                        float colMajor[16]{};
                        for (int i = 0; i < 16; ++i) {
                            colMajor[i] = static_cast<float>(task.svgPerspective.cols[static_cast<std::size_t>(i)]);
                        }
                        canvas->concat(SkM44::ColMajor(colMajor));
                    }
                    const auto& svgDoc = *task.svgDoc;
                    stucanvas::svgx::SvgXTransform rootTransform{};
                    if (svgDoc.width > 0.0 && svgDoc.height > 0.0) {
                        rootTransform.sx = static_cast<double>(slot.width) / svgDoc.width;
                        rootTransform.sy = static_cast<double>(slot.height) / svgDoc.height;
                    }
                    graphics_detail::renderSvgXNode(canvas, svgDoc.root, rootTransform);
                    canvas->restore();
                };

                bool resolvedFromMsaa = false;
                if (effectiveMsaa > 1U) {
                    GpuImageHandle msaaHandle = acquirePooledMsaaImage(slot.width, slot.height, effectiveMsaa, false);
                    auto& msaaSlot = getImageSlot(msaaHandle);

                    GrVkImageInfo msaaInfo{};
                    msaaInfo.fImage = msaaSlot.image;
                    msaaInfo.fImageTiling = VK_IMAGE_TILING_OPTIMAL;
                    msaaInfo.fImageLayout = msaaSlot.layout;
                    msaaInfo.fFormat = VK_FORMAT_R8G8B8A8_UNORM;
                    msaaInfo.fImageUsageFlags = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                                                VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                                VK_IMAGE_USAGE_TRANSFER_DST_BIT;
                    msaaInfo.fSampleCount = static_cast<uint32_t>(effectiveMsaa);
                    msaaInfo.fLevelCount = 1;
                    msaaInfo.fCurrentQueueFamily = graphicsQueueFamily;

                    const GrBackendRenderTarget rt = GrBackendRenderTargets::MakeVk(
                        static_cast<int>(slot.width), static_cast<int>(slot.height), msaaInfo);
                    sk_sp<SkSurface> surface = SkSurfaces::WrapBackendRenderTarget(
                        grContext.get(), rt, kTopLeft_GrSurfaceOrigin,
                        kRGBA_8888_SkColorType, SkColorSpace::MakeSRGB(), nullptr);

                    if (surface) {
                        drawSvgXToCanvas(surface->getCanvas());
                        const skgpu::MutableTextureState transferSrcState =
                            skgpu::MutableTextureStates::MakeVulkan(VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, graphicsQueueFamily);
                        grContext->flush(surface.get(), GrFlushInfo{}, &transferSrcState);
                        grContext->submit(GrSyncCpu::kNo);
                        msaaSlot.layout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;

                        throttleRetireQueue();
                        VkCommandBufferAllocateInfo cmdAlloc{};
                        cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                        cmdAlloc.commandPool = commandPool;
                        cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                        cmdAlloc.commandBufferCount = 1;
                        VkCommandBuffer cmd = VK_NULL_HANDLE;
                        if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                            throw std::runtime_error("GraphicsHub::submit(RenderSvgX MSAA): vkAllocateCommandBuffers failed");
                        }
                        VkCommandBufferBeginInfo beginInfo{};
                        beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                        beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                        if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                            vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                            throw std::runtime_error("GraphicsHub::submit(RenderSvgX MSAA): vkBeginCommandBuffer failed");
                        }

                        std::array<VkImageMemoryBarrier2, 2> preBarriers{};
                        // Flush Skia color-attachment / DCC caches on msaaSlot before vkCmdResolveImage reads it
                        preBarriers[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                        preBarriers[0].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                        preBarriers[0].srcAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
                        preBarriers[0].dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
                        preBarriers[0].dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
                        preBarriers[0].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                        preBarriers[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                        preBarriers[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                        preBarriers[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                        preBarriers[0].image = msaaSlot.image;
                        preBarriers[0].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                        preBarriers[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                        preBarriers[1].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                        preBarriers[1].srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                        preBarriers[1].dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
                        preBarriers[1].dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
                        preBarriers[1].oldLayout = slot.layout;
                        preBarriers[1].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                        preBarriers[1].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                        preBarriers[1].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                        preBarriers[1].image = slot.image;
                        preBarriers[1].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                        VkDependencyInfo preDep{
                            VK_STRUCTURE_TYPE_DEPENDENCY_INFO, nullptr, 0, 0, nullptr, 0, nullptr,
                            static_cast<std::uint32_t>(preBarriers.size()), preBarriers.data()};
                        vkCmdPipelineBarrier2(cmd, &preDep);

                        VkImageResolve resolveRegion{};
                        resolveRegion.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                        resolveRegion.srcOffset = {0, 0, 0};
                        resolveRegion.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                        resolveRegion.dstOffset = {0, 0, 0};
                        resolveRegion.extent = {slot.width, slot.height, 1};
                        vkCmdResolveImage(cmd,
                                          msaaSlot.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                          slot.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                          1U, &resolveRegion);

                        VkImageMemoryBarrier2 postDst{};
                        postDst.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                        postDst.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
                        postDst.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
                        postDst.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                        postDst.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT;
                        postDst.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                        postDst.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                        postDst.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                        postDst.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                        postDst.image = slot.image;
                        postDst.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                        VkDependencyInfo postDep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO, nullptr, 0, 0, nullptr, 0, nullptr, 1, &postDst};
                        vkCmdPipelineBarrier2(cmd, &postDep);
                        vkEndCommandBuffer(cmd);

                        const std::uint64_t signalVal = task.assignedTimeline;
                        VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, cmd, 0};
                        VkSemaphoreSubmitInfo sigInfo{
                            VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                            timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                        VkSubmitInfo2 submitInfo{};
                        submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                        submitInfo.commandBufferInfoCount = 1;
                        submitInfo.pCommandBufferInfos = &cmdInfo;
                        submitInfo.signalSemaphoreInfoCount = 1;
                        submitInfo.pSignalSemaphoreInfos = &sigInfo;
                        if (vkQueueSubmit2(graphicsQueue, 1, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                            vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                            throw std::runtime_error("GraphicsHub::submit(RenderSvgX MSAA): vkQueueSubmit2 failed");
                        }

                        slot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                        stampSignal(slot, signalVal);
                        stampSignal(msaaSlot, signalVal);
                        lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);

                        Impl::RetiredGpuResources ret{};
                        ret.signalValue = signalVal;
                        ret.cmd = cmd;
                        retireQueue.push_back(std::move(ret));
                        resolvedFromMsaa = true;
                    }
                }

                if (!resolvedFromMsaa) {
                    auto surface = wrapImageSurface(slot);
                    if (!surface) {
                        throw std::runtime_error("GraphicsHub::submit(RenderSvgX): failed to wrap VkImage");
                    }
                    drawSvgXToCanvas(surface->getCanvas());
                    syncImageLayoutFromSurface(slot, surface.get());
                    grContext->flushAndSubmit(GrSyncCpu::kNo);
                    if (timelineSemaphore != VK_NULL_HANDLE && graphicsQueue != VK_NULL_HANDLE) {
                        const std::uint64_t signalVal = task.assignedTimeline;
                        signalTimelineEmpty(signalVal);
                        stampSignal(slot, signalVal);
                    }
                }
                break;
            }
            case Impl::PendingTask::Kind::RenderVortex3D: {
                auto& slot = getImageSlot(task.target);
                if (!vortexRenderer) {
                    vortexRenderer = std::make_unique<vortex::OptixRenderer>(configuredVortexOptixIrPath);
                }
                auto& scene = *task.vortexScene;
                vortex::RenderSync sync{};
                const bool useExt = externalInteropEnabled &&
                    slot.dedicatedMemory != VK_NULL_HANDLE &&
                    slot.exportedMemoryFd >= 0 &&
                    slot.vortexDoneSem != VK_NULL_HANDLE &&
                    slot.vortexDoneSemFd >= 0;
                if (useExt) {
                    scene.render_settings.external_target = vortex::ExternalImageTarget{
                        .memory_fd = ::dup(slot.exportedMemoryFd),
                        .allocation_size = slot.allocationSize,
                        .offset = 0U,
                        .width = slot.width,
                        .height = slot.height,
                        .format = vortex::PixelFormat::RGBA8_UNorm,
                    };
                    sync.signal_semaphores.push_back(vortex::VulkanExternalSemaphore{
                        .fd = ::dup(slot.vortexDoneSemFd),
                        .is_timeline = false,
                        .timeline_value = 0U,
                    });
                }

                auto res = vortexRenderer->render_async(scene, sync);
                if (!res.has_value()) {
                    throw std::runtime_error(std::string("GraphicsHub::submit(RenderVortex3D): ") + std::string(res.error().message));
                }

                if (useExt) {
                    throttleRetireQueue();
                    Impl::RetiredGpuResources ret{};
                    VkCommandBufferAllocateInfo cmdAlloc{};
                    cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                    cmdAlloc.commandPool = commandPool;
                    cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                    cmdAlloc.commandBufferCount = 1U;
                    if (vkAllocateCommandBuffers(device, &cmdAlloc, &ret.cmd) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkAllocateCommandBuffers failed");
                    }
                    VkCommandBufferBeginInfo beg{};
                    beg.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                    beg.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                    if (vkBeginCommandBuffer(ret.cmd, &beg) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkBeginCommandBuffer failed");
                    }
                    VkImageMemoryBarrier2 barrier{};
                    barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    barrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
                    barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    barrier.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                    barrier.oldLayout = slot.layout;
                    barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    barrier.image = slot.image;
                    barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    VkDependencyInfo dep{};
                    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dep.imageMemoryBarrierCount = 1U;
                    dep.pImageMemoryBarriers = &barrier;
                    vkCmdPipelineBarrier2(ret.cmd, &dep);
                    if (vkEndCommandBuffer(ret.cmd) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkEndCommandBuffer failed");
                    }
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkSemaphoreSubmitInfo waitSem{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, slot.vortexDoneSem, 0U, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0U};
                    VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, ret.cmd, 0U};
                    VkSemaphoreSubmitInfo sigInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0U};
                    VkSubmitInfo2 submitInfo{};
                    submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                    submitInfo.waitSemaphoreInfoCount = 1U;
                    submitInfo.pWaitSemaphoreInfos = &waitSem;
                    submitInfo.commandBufferInfoCount = 1U;
                    submitInfo.pCommandBufferInfos = &cmdInfo;
                    submitInfo.signalSemaphoreInfoCount = 1U;
                    submitInfo.pSignalSemaphoreInfos = &sigInfo;
                    if (vkQueueSubmit2(graphicsQueue, 1U, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkQueueSubmit2 failed");
                    }
                    slot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    stampSignal(slot, signalVal);
                    lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                    ret.signalValue = signalVal;
                    retireQueue.push_back(std::move(ret));
                } else {
                    throttleRetireQueue();
                    res->wait();
                    const std::size_t imgBytes = static_cast<std::size_t>(slot.width) * slot.height * 4U;
                    std::vector<std::uint8_t> rgba(imgBytes);
                    auto copyRes = res->copy_to_host(rgba.data(), rgba.size());
                    if (!copyRes.has_value()) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): copy_to_host failed");
                    }
                    VkBuffer stagingBuf = VK_NULL_HANDLE;
                    void* stagingAlloc = nullptr;
                    void* stagingMapped = nullptr;
                    VkBufferCreateInfo bInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, nullptr, 0, imgBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VK_SHARING_MODE_EXCLUSIVE, 0, nullptr};
                    if (detail::vma::createBuffer(allocator, &bInfo, true, &stagingBuf, &stagingAlloc) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): createBuffer failed");
                    }
                    if (detail::vma::mapMemory(allocator, stagingAlloc, &stagingMapped) != VK_SUCCESS) {
                        detail::vma::destroyBuffer(allocator, stagingBuf, stagingAlloc);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): mapMemory failed");
                    }
                    std::memcpy(stagingMapped, rgba.data(), imgBytes);
                    detail::vma::flushAllocation(allocator, stagingAlloc, 0, imgBytes);
                    detail::vma::unmapMemory(allocator, stagingAlloc);
                    Impl::RetiredGpuResources ret{};
                    ret.extraBuffers.push_back({stagingBuf, stagingAlloc});
                    VkCommandBufferAllocateInfo cmdAlloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, nullptr, commandPool, VK_COMMAND_BUFFER_LEVEL_PRIMARY, 1U};
                    if (vkAllocateCommandBuffers(device, &cmdAlloc, &ret.cmd) != VK_SUCCESS) {
                        detail::vma::destroyBuffer(allocator, stagingBuf, stagingAlloc);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkAllocateCommandBuffers failed");
                    }
                    VkCommandBufferBeginInfo beg{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, nullptr, VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT, nullptr};
                    if (vkBeginCommandBuffer(ret.cmd, &beg) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        detail::vma::destroyBuffer(allocator, stagingBuf, stagingAlloc);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkBeginCommandBuffer failed");
                    }
                    VkImageMemoryBarrier2 pre{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2, nullptr, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, slot.layout, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0, 0, slot.image, {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}};
                    VkDependencyInfo preDep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO, nullptr, 0, 0, nullptr, 0, nullptr, 1, &pre};
                    vkCmdPipelineBarrier2(ret.cmd, &preDep);
                    VkBufferImageCopy region{0, 0, 0, {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, {0, 0, 0}, {slot.width, slot.height, 1}};
                    vkCmdCopyBufferToImage(ret.cmd, stagingBuf, slot.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1U, &region);
                    VkImageMemoryBarrier2 post{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2, nullptr, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_MEMORY_READ_BIT, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, 0, 0, slot.image, {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}};
                    VkDependencyInfo postDep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO, nullptr, 0, 0, nullptr, 0, nullptr, 1, &post};
                    vkCmdPipelineBarrier2(ret.cmd, &postDep);
                    if (vkEndCommandBuffer(ret.cmd) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        detail::vma::destroyBuffer(allocator, stagingBuf, stagingAlloc);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkEndCommandBuffer failed");
                    }
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, ret.cmd, 0U};
                    VkSemaphoreSubmitInfo sigInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0U};
                    VkSubmitInfo2 submitInfo{VK_STRUCTURE_TYPE_SUBMIT_INFO_2, nullptr, 0, 0, nullptr, 1, &cmdInfo, 1, &sigInfo};
                    if (vkQueueSubmit2(graphicsQueue, 1U, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        detail::vma::destroyBuffer(allocator, stagingBuf, stagingAlloc);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkQueueSubmit2 failed");
                    }
                    slot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    stampSignal(slot, signalVal);
                    lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                    ret.signalValue = signalVal;
                    retireQueue.push_back(std::move(ret));
                }
                break;
            }
            case Impl::PendingTask::Kind::BlendImages: {
                throttleRetireQueue();
                auto& targetSlot = getImageSlot(task.target);
                const bool hasBg = (task.background.slot != 0);
                Impl::ImageSlot* bgSlot = hasBg ? &getImageSlot(task.background) : nullptr;
                if (grContext) {
                    grContext->flushAndSubmit(GrSyncCpu::kNo);
                }

                struct alignas(16) BlendLayerGpu {
                    float invHRow0[4];
                    float invHRow1[4];
                    float invHRow2[4];
                    float uvRect[4];
                    float size[2];
                    float dispSize[2];
                    float opacity;
                    std::uint32_t blendMode;
                    float borderRadius;
                    float borderWidth;
                    std::uint32_t texIndex;
                    std::uint32_t maskTexIndex;
                    std::uint32_t maskMode;
                    float shadowBlur;
                    float borderColor[4];
                    float shadowColor[4];
                    float colorGrade0[4];
                    float colorGrade1[4];
                    float fxParams[4];
                    float chromaKey0[4];
                    float chromaKey1[4];
                };
                static_assert(sizeof(BlendLayerGpu) == 224);

                auto computeInvH = [](const BlendLayer& l, float dispW, float dispH) -> std::array<float, 9> {
                    if (l.useCustomHomography) {
                        return l.customInvHomography;
                    }
                    if (dispW <= 1e-6f || dispH <= 1e-6f) {
                        return {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
                    }
                    const double ax = static_cast<double>(l.localPivotRatioX);
                    const double ay = static_cast<double>(l.localPivotRatioY);
                    const double pivotX = static_cast<double>(l.destTopLeftX) + ax * static_cast<double>(dispW);
                    const double pivotY = static_cast<double>(l.destTopLeftY) + ay * static_cast<double>(dispH);

                    const double cosR = std::cos(static_cast<double>(l.rotationRad));
                    const double sinR = std::sin(static_cast<double>(l.rotationRad));
                    const double cosP = std::cos(static_cast<double>(l.pitchRad));
                    const double sinP = std::sin(static_cast<double>(l.pitchRad));
                    const double cosY = std::cos(static_cast<double>(l.yawRad));
                    const double sinY = std::sin(static_cast<double>(l.yawRad));
                    const double invF = 1.0 / std::max(50.0, static_cast<double>(l.perspectiveDistance));

                    auto evalPt = [&](double u, double v) -> std::array<double, 3> {
                        const double lx = (u - ax) * static_cast<double>(dispW);
                        const double ly = (v - ay) * static_cast<double>(dispH);
                        const double sx_ = lx + static_cast<double>(l.skewX) * ly;
                        const double sy_ = static_cast<double>(l.skewY) * lx + ly;
                        const double rx = sx_ * cosR - sy_ * sinR;
                        const double ry = sx_ * sinR + sy_ * cosR;
                        const double x1 = rx * cosY;
                        const double z1 = -rx * sinY;
                        const double y2 = ry * cosP - z1 * sinP;
                        const double z2 = ry * sinP + z1 * cosP;
                        const double w = 1.0 + z2 * invF;
                        return {pivotX * w + x1, pivotY * w + y2, w};
                    };
                    const auto c0 = evalPt(0.0, 0.0);
                    const auto c1 = evalPt(1.0, 0.0);
                    const auto c2 = evalPt(0.0, 1.0);
                    // H columns: col0 = c1 - c0, col1 = c2 - c0, col2 = c0
                    const double h00 = c1[0] - c0[0], h01 = c2[0] - c0[0], h02 = c0[0];
                    const double h10 = c1[1] - c0[1], h11 = c2[1] - c0[1], h12 = c0[1];
                    const double h20 = c1[2] - c0[2], h21 = c2[2] - c0[2], h22 = c0[2];

                    const double det =
                        h00 * (h11 * h22 - h12 * h21) -
                        h01 * (h10 * h22 - h12 * h20) +
                        h02 * (h10 * h21 - h11 * h20);
                    if (std::abs(det) <= 1e-12) {
                        return {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
                    }
                    const double invDet = 1.0 / det;
                    return {
                        static_cast<float>((h11 * h22 - h12 * h21) * invDet),
                        static_cast<float>((h02 * h21 - h01 * h22) * invDet),
                        static_cast<float>((h01 * h12 - h02 * h11) * invDet),
                        static_cast<float>((h12 * h20 - h10 * h22) * invDet),
                        static_cast<float>((h00 * h22 - h02 * h20) * invDet),
                        static_cast<float>((h02 * h10 - h00 * h12) * invDet),
                        static_cast<float>((h10 * h21 - h11 * h20) * invDet),
                        static_cast<float>((h01 * h20 - h00 * h21) * invDet),
                        static_cast<float>((h00 * h11 - h01 * h10) * invDet),
                    };
                };

                std::uint64_t maxWaitTimeline = 0;
                std::vector<BlendLayerGpu> gpuLayers;
                std::vector<Impl::ImageSlot*> sampledSlots;
                gpuLayers.reserve(task.blendLayers.size());
                sampledSlots.reserve(16U);

                for (std::size_t i = 0; i < task.blendLayers.size(); ++i) {
                    const auto& l = task.blendLayers[i];
                    maxWaitTimeline = std::max(maxWaitTimeline, l.waitTimelineValue);
                    auto& lSlot = getImageSlot(l.image);
                    const std::uint32_t texIdx = static_cast<std::uint32_t>(sampledSlots.size());
                    sampledSlots.push_back(&lSlot);

                    std::uint32_t maskTexIdx = 0U;
                    std::uint32_t effectiveMaskMode = 0U;
                    if (l.maskMode != BlendMaskMode::None && l.maskImage.slot != 0) {
                        auto& mSlot = getImageSlot(l.maskImage);
                        maskTexIdx = static_cast<std::uint32_t>(sampledSlots.size());
                        sampledSlots.push_back(&mSlot);
                        effectiveMaskMode = static_cast<std::uint32_t>(l.maskMode);
                    }

                    const float dispW = static_cast<float>(lSlot.width) * l.scaleX;
                    const float dispH = static_cast<float>(lSlot.height) * l.scaleY;
                    const auto invH = computeInvH(l, dispW, dispH);

                    BlendLayerGpu gl{};
                    gl.invHRow0[0] = invH[0]; gl.invHRow0[1] = invH[1]; gl.invHRow0[2] = invH[2]; gl.invHRow0[3] = 0.0f;
                    gl.invHRow1[0] = invH[3]; gl.invHRow1[1] = invH[4]; gl.invHRow1[2] = invH[5]; gl.invHRow1[3] = 0.0f;
                    gl.invHRow2[0] = invH[6]; gl.invHRow2[1] = invH[7]; gl.invHRow2[2] = invH[8]; gl.invHRow2[3] = 0.0f;
                    for (std::size_t c = 0; c < 4U; ++c) {
                        gl.uvRect[c] = l.uvRect[c];
                        gl.borderColor[c] = l.borderColor[c];
                        gl.shadowColor[c] = l.shadowColor[c];
                    }
                    gl.size[0] = static_cast<float>(lSlot.width);
                    gl.size[1] = static_cast<float>(lSlot.height);
                    gl.dispSize[0] = dispW;
                    gl.dispSize[1] = dispH;
                    gl.opacity = l.opacity;
                    gl.blendMode = static_cast<std::uint32_t>(l.blendMode);
                    gl.borderRadius = l.borderRadius;
                    gl.borderWidth = l.borderWidth;
                    gl.texIndex = texIdx;
                    gl.maskTexIndex = maskTexIdx;
                    gl.maskMode = effectiveMaskMode;
                    gl.shadowBlur = l.shadowBlur;
                    gl.colorGrade0[0] = l.filter.exposure;
                    gl.colorGrade0[1] = l.filter.contrast;
                    gl.colorGrade0[2] = l.filter.saturation;
                    gl.colorGrade0[3] = l.filter.gamma;
                    gl.colorGrade1[0] = l.filter.temperature;
                    gl.colorGrade1[1] = l.filter.tint;
                    gl.colorGrade1[2] = l.filter.hueShiftRad;
                    gl.colorGrade1[3] = l.filter.invert;
                    gl.fxParams[0] = l.filter.grayscale;
                    gl.fxParams[1] = l.filter.vignette;
                    gl.fxParams[2] = l.filter.blurRadius;
                    gl.fxParams[3] = l.filter.chromaticAberration;
                    gl.chromaKey0[0] = l.filter.chromaKeyColor[0];
                    gl.chromaKey0[1] = l.filter.chromaKeyColor[1];
                    gl.chromaKey0[2] = l.filter.chromaKeyColor[2];
                    gl.chromaKey0[3] = l.filter.chromaKeyEnabled ? 1.0f : 0.0f;
                    gl.chromaKey1[0] = l.filter.chromaKeySimilarity;
                    gl.chromaKey1[1] = l.filter.chromaKeySmoothness;
                    gpuLayers.push_back(gl);
                }

                const VkDeviceSize layerBufSize = std::max<VkDeviceSize>(
                    sizeof(BlendLayerGpu), gpuLayers.size() * sizeof(BlendLayerGpu));
                constexpr VkBufferUsageFlags bdaUsage =
                    VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
                VkBuffer layerBuf = VK_NULL_HANDLE;
                void* layerAlloc = nullptr;
                VkDeviceAddress layersBda = 0;
                const std::size_t layerBufSlot =
                    acquirePooledHostBuffer(layerBufSize, bdaUsage, layerBuf, layerAlloc, layersBda);
                if (!gpuLayers.empty()) {
                    void* mapped = nullptr;
                    if (detail::vma::mapMemory(allocator, layerAlloc, &mapped) == VK_SUCCESS &&
                        mapped != nullptr) {
                        std::memcpy(mapped, gpuLayers.data(), gpuLayers.size() * sizeof(BlendLayerGpu));
                        detail::vma::flushAllocation(allocator, layerAlloc, 0, layerBufSize);
                        detail::vma::unmapMemory(allocator, layerAlloc);
                    }
                }

                VkBuffer userParamsBuf = VK_NULL_HANDLE;
                void* userParamsAlloc = nullptr;
                VkDeviceAddress userParamsBda = 0;
                std::size_t userParamsBufSlot = SIZE_MAX;
                std::uint32_t userParamsBytes = 0;
                if (task.blendCustomShader.has_value() && !task.blendCustomShader->userParams.empty()) {
                    userParamsBytes = static_cast<std::uint32_t>(task.blendCustomShader->userParams.size());
                    try {
                        userParamsBufSlot = acquirePooledHostBuffer(
                            userParamsBytes, bdaUsage, userParamsBuf, userParamsAlloc, userParamsBda);
                    } catch (...) {
                        releasePooledHostBuffer(layerBufSlot, 0U);
                        throw;
                    }
                    void* mapped = nullptr;
                    if (detail::vma::mapMemory(allocator, userParamsAlloc, &mapped) == VK_SUCCESS &&
                        mapped != nullptr) {
                        std::memcpy(mapped, task.blendCustomShader->userParams.data(), userParamsBytes);
                        detail::vma::flushAllocation(allocator, userParamsAlloc, 0, userParamsBytes);
                        detail::vma::unmapMemory(allocator, userParamsAlloc);
                    }
                }

                auto releaseBlendBuffers = [&](std::uint64_t sig) noexcept {
                    releasePooledHostBuffer(layerBufSlot, sig);
                    if (userParamsBufSlot != SIZE_MAX) {
                        releasePooledHostBuffer(userParamsBufSlot, sig);
                    }
                };

                VkImageView outView = VK_NULL_HANDLE;
                VkImageView bgView = VK_NULL_HANDLE;
                std::vector<VkImageView> layerViews;
                layerViews.reserve(sampledSlots.size());
                try {
                    outView = getOrCreateImageColorView(targetSlot);
                    bgView = hasBg ? getOrCreateImageColorView(*bgSlot) : outView;
                    for (auto* ls : sampledSlots) {
                        layerViews.push_back(getOrCreateImageColorView(*ls));
                    }
                } catch (...) {
                    releaseBlendBuffers(0U);
                    throw;
                }

                VkDescriptorSetAllocateInfo dsAlloc{};
                dsAlloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
                dsAlloc.descriptorPool = blendDescPool;
                dsAlloc.descriptorSetCount = 1;
                dsAlloc.pSetLayouts = &blendDescLayout;
                VkDescriptorSet descSet = VK_NULL_HANDLE;
                if (vkAllocateDescriptorSets(device, &dsAlloc, &descSet) != VK_SUCCESS) {
                    releaseBlendBuffers(0U);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkAllocateDescriptorSets failed");
                }

                VkDescriptorImageInfo outInfo{VK_NULL_HANDLE, outView, VK_IMAGE_LAYOUT_GENERAL};
                VkDescriptorImageInfo bgInfo{VK_NULL_HANDLE, bgView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                std::array<VkDescriptorImageInfo, 16> layerInfos{};
                for (std::size_t i = 0; i < 16; ++i) {
                    layerInfos[i] = {
                        VK_NULL_HANDLE,
                        i < layerViews.size() ? layerViews[i] : bgView,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                }

                std::array<VkWriteDescriptorSet, 3> writes{};
                writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[0].dstSet = descSet;
                writes[0].dstBinding = 0;
                writes[0].descriptorCount = 1;
                writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
                writes[0].pImageInfo = &outInfo;
                writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[1].dstSet = descSet;
                writes[1].dstBinding = 1;
                writes[1].descriptorCount = 1;
                writes[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
                writes[1].pImageInfo = &bgInfo;
                writes[2].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[2].dstSet = descSet;
                writes[2].dstBinding = 2;
                writes[2].descriptorCount = 16;
                writes[2].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
                writes[2].pImageInfo = layerInfos.data();
                vkUpdateDescriptorSets(
                    device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);

                VkShaderEXT activeShader = blendShader;
                if (task.blendCustomShader.has_value() && !task.blendCustomShader->slangSource.empty()) {
                    try {
                        activeShader = compileOrGetCustomBlendShader(task.blendCustomShader->slangSource);
                    } catch (...) {
                        vkFreeDescriptorSets(device, blendDescPool, 1, &descSet);
                        releaseBlendBuffers(0U);
                        throw;
                    }
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    vkFreeDescriptorSets(device, blendDescPool, 1, &descSet);
                    releaseBlendBuffers(0U);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkAllocateCommandBuffers failed");
                }

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkFreeDescriptorSets(device, blendDescPool, 1, &descSet);
                    releaseBlendBuffers(0U);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkBeginCommandBuffer failed");
                }

                std::vector<VkImageMemoryBarrier2> barriers;
                auto pushBarrier = [&](VkImage img, VkImageLayout oldLayout, VkImageLayout newLayout,
                                       VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
                                       VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess) {
                    VkImageMemoryBarrier2 b{};
                    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    b.srcStageMask = srcStage;
                    b.srcAccessMask = srcAccess;
                    b.dstStageMask = dstStage;
                    b.dstAccessMask = dstAccess;
                    b.oldLayout = oldLayout;
                    b.newLayout = newLayout;
                    b.image = img;
                    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    barriers.push_back(b);
                };

                pushBarrier(targetSlot.image, targetSlot.layout, VK_IMAGE_LAYOUT_GENERAL,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                if (hasBg && bgSlot->layout != VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) {
                    pushBarrier(bgSlot->image, bgSlot->layout, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
                    bgSlot->layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                }
                for (auto* ls : sampledSlots) {
                    if (ls->layout != VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) {
                        pushBarrier(ls->image, ls->layout, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                    VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
                        ls->layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    }
                }

                VkDependencyInfo dep{};
                dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
                dep.pImageMemoryBarriers = barriers.data();
                vkCmdPipelineBarrier2(cmd, &dep);

                const VkShaderStageFlagBits stage = VK_SHADER_STAGE_COMPUTE_BIT;
                pfnCmdBindShaders(cmd, 1, &stage, &activeShader);
                vkCmdBindDescriptorSets(
                    cmd, VK_PIPELINE_BIND_POINT_COMPUTE, blendPipeLayout, 0, 1, &descSet, 0, nullptr);

                struct BlendPush {
                    std::uint64_t layersAddress;
                    std::uint64_t userParamsAddress;
                    std::uint32_t bgWidth;
                    std::uint32_t bgHeight;
                    std::uint32_t layerCount;
                    std::uint32_t hasBackground;
                    std::uint32_t userParamsBytes;
                    float timeSeconds;
                    float progress;
                    std::uint32_t pad0;
                } push{
                    layersBda,
                    userParamsBda,
                    targetSlot.width,
                    targetSlot.height,
                    static_cast<std::uint32_t>(gpuLayers.size()),
                    hasBg ? 1U : 0U,
                    userParamsBytes,
                    task.blendCustomShader.has_value() ? task.blendCustomShader->timeSeconds : 0.0f,
                    task.blendCustomShader.has_value() ? task.blendCustomShader->progress : 0.0f,
                    0U};
                static_assert(sizeof(BlendPush) == 48);
                vkCmdPushConstants(
                    cmd, blendPipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
                vkCmdDispatch(cmd, (targetSlot.width + 15U) / 16U, (targetSlot.height + 15U) / 16U, 1U);

                barriers.clear();
                pushBarrier(targetSlot.image, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT);
                dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
                dep.pImageMemoryBarriers = barriers.data();
                vkCmdPipelineBarrier2(cmd, &dep);
                targetSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

                if (vkEndCommandBuffer(cmd) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkFreeDescriptorSets(device, blendDescPool, 1, &descSet);
                    releaseBlendBuffers(0U);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkEndCommandBuffer failed");
                }

                const std::uint64_t signalVal = task.assignedTimeline;
                // Guard against self-deadlock if a caller passes a future waitTimelineValue >= signalVal.
                if (maxWaitTimeline >= signalVal) {
                    maxWaitTimeline = (signalVal > 0U) ? (signalVal - 1U) : 0U;
                }
                VkSemaphoreSubmitInfo waitSemInfo{};
                waitSemInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                waitSemInfo.semaphore = timelineSemaphore;
                waitSemInfo.value = maxWaitTimeline;
                waitSemInfo.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;

                VkCommandBufferSubmitInfo cmdSub{};
                cmdSub.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
                cmdSub.commandBuffer = cmd;

                VkSemaphoreSubmitInfo sigSemInfo{};
                sigSemInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                sigSemInfo.semaphore = timelineSemaphore;
                sigSemInfo.value = signalVal;
                sigSemInfo.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;

                VkSubmitInfo2 submit2{};
                submit2.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submit2.waitSemaphoreInfoCount = (maxWaitTimeline > 0) ? 1U : 0U;
                submit2.pWaitSemaphoreInfos = (maxWaitTimeline > 0) ? &waitSemInfo : nullptr;
                submit2.commandBufferInfoCount = 1;
                submit2.pCommandBufferInfos = &cmdSub;
                submit2.signalSemaphoreInfoCount = 1;
                submit2.pSignalSemaphoreInfos = &sigSemInfo;

                if (vkQueueSubmit2(graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkFreeDescriptorSets(device, blendDescPool, 1, &descSet);
                    releaseBlendBuffers(0U);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkQueueSubmit2 failed");
                }

                releaseBlendBuffers(signalVal);
                stampSignal(targetSlot, signalVal);
                if (hasBg && bgSlot != nullptr) {
                    stampSignal(*bgSlot, signalVal);
                }
                for (auto* ls : sampledSlots) {
                    stampSignal(*ls, signalVal);
                }
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.descSet = descSet;
                retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::EncodeVideoFrame: {
                throttleRetireQueue();
                if (!ffmpegCtx || !ffmpegCtx->isHardwareEncodeSupported() ||
                    !shaderObjectEnabled || nv12Shader == VK_NULL_HANDLE) {
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): Vulkan Video hardware encode not active");
                }
                auto& srcSlot = getImageSlot(task.target);
                Impl::RetiredGpuResources ret{};
                auto& allViews = ret.views;
                allViews.reserve(2U);
                std::vector<VkImageMemoryBarrier2> barriers;
                barriers.reserve(3U);
                std::vector<VkSemaphoreSubmitInfo> waitSems;
                waitSems.reserve(3U);
                std::vector<VkSemaphoreSubmitInfo> sigSems;
                sigSems.reserve(3U);
                auto acquired = ffmpegCtx->acquireNv12Frame(task.videoEncoder.sessionId, task.videoPts);

                VkImageView srcView = VK_NULL_HANDLE;
                VkImageView yView = VK_NULL_HANDLE;
                VkImageView uvView = VK_NULL_HANDLE;

                auto makeView = [&](VkImage img, VkFormat fmt, VkImageAspectFlags aspect) -> VkImageView {
                    VkImageViewCreateInfo ivInfo{};
                    ivInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                    ivInfo.image = img;
                    ivInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
                    ivInfo.format = fmt;
                    ivInfo.subresourceRange.aspectMask = aspect;
                    ivInfo.subresourceRange.baseMipLevel = 0;
                    ivInfo.subresourceRange.levelCount = 1;
                    ivInfo.subresourceRange.baseArrayLayer = 0;
                    ivInfo.subresourceRange.layerCount = 1;
                    VkImageView view = VK_NULL_HANDLE;
                    if (vkCreateImageView(device, &ivInfo, nullptr, &view) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkCreateImageView failed");
                    }
                    allViews.push_back(view);
                    return view;
                };

                try {
                    ret.pinnedVideoFrame = ffmpegCtx->retainNv12Frame(acquired);
                    srcView = getOrCreateImageColorView(srcSlot);
                    const VkImage nv12Img0 = reinterpret_cast<VkImage>(acquired.img0);
                    const VkImage nv12Img1 = acquired.multiplaneSingleImage
                        ? nv12Img0
                        : reinterpret_cast<VkImage>(acquired.img1);
                    yView = makeView(
                        nv12Img0, VK_FORMAT_R8_UNORM,
                        acquired.multiplaneSingleImage ? VK_IMAGE_ASPECT_PLANE_0_BIT : VK_IMAGE_ASPECT_COLOR_BIT);
                    uvView = makeView(
                        nv12Img1, VK_FORMAT_R8G8_UNORM,
                        acquired.multiplaneSingleImage ? VK_IMAGE_ASPECT_PLANE_1_BIT : VK_IMAGE_ASPECT_COLOR_BIT);
                } catch (...) {
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                    throw;
                }

                VkDescriptorSet descSet = VK_NULL_HANDLE;
                VkDescriptorSetAllocateInfo dsAlloc{};
                dsAlloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
                dsAlloc.descriptorPool = nv12DescPool;
                dsAlloc.descriptorSetCount = 1;
                dsAlloc.pSetLayouts = &nv12DescLayout;
                if (vkAllocateDescriptorSets(device, &dsAlloc, &descSet) != VK_SUCCESS) {
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkAllocateDescriptorSets failed");
                }

                VkDescriptorImageInfo srcInfo{VK_NULL_HANDLE, srcView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                VkDescriptorImageInfo yInfo{VK_NULL_HANDLE, yView, VK_IMAGE_LAYOUT_GENERAL};
                VkDescriptorImageInfo uvInfo{VK_NULL_HANDLE, uvView, VK_IMAGE_LAYOUT_GENERAL};
                std::array<VkWriteDescriptorSet, 3> writes{};
                writes[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 0, 0, 1, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, &srcInfo, nullptr, nullptr};
                writes[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &yInfo, nullptr, nullptr};
                writes[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 2, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &uvInfo, nullptr, nullptr};
                vkUpdateDescriptorSets(device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);

                VkCommandBuffer cmd = VK_NULL_HANDLE;
                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    vkFreeDescriptorSets(device, nv12DescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkAllocateCommandBuffers failed");
                }

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                const auto discardFrame = [&] {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkFreeDescriptorSets(device, nv12DescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                };
                if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                    discardFrame();
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkBeginCommandBuffer failed");
                }

                auto pushBarrier = [&](VkImage img, VkImageLayout oldL, VkImageLayout newL,
                                       VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
                                       VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess) {
                    if (oldL == newL) {
                        return;
                    }
                    VkImageMemoryBarrier2 b{};
                    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    b.srcStageMask = srcStage;
                    b.srcAccessMask = srcAccess;
                    b.dstStageMask = dstStage;
                    b.dstAccessMask = dstAccess;
                    b.oldLayout = oldL;
                    b.newLayout = newL;
                    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    b.image = img;
                    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    barriers.push_back(b);
                };

                const VkImage nv12Img0 = reinterpret_cast<VkImage>(acquired.img0);
                const VkImage nv12Img1 = reinterpret_cast<VkImage>(acquired.img1);
                pushBarrier(srcSlot.image, srcSlot.layout, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
                pushBarrier(nv12Img0, static_cast<VkImageLayout>(acquired.layout0), VK_IMAGE_LAYOUT_GENERAL,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                if (!acquired.multiplaneSingleImage && nv12Img1 != VK_NULL_HANDLE) {
                    pushBarrier(nv12Img1, static_cast<VkImageLayout>(acquired.layout1), VK_IMAGE_LAYOUT_GENERAL,
                                VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0,
                                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                }
                if (!barriers.empty()) {
                    VkDependencyInfo dep{};
                    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
                    dep.pImageMemoryBarriers = barriers.data();
                    vkCmdPipelineBarrier2(cmd, &dep);
                }

                const VkShaderStageFlagBits computeStage = VK_SHADER_STAGE_COMPUTE_BIT;
                pfnCmdBindShaders(cmd, 1, &computeStage, &nv12Shader);
                vkCmdBindDescriptorSets(
                    cmd, VK_PIPELINE_BIND_POINT_COMPUTE, nv12PipeLayout, 0, 1, &descSet, 0, nullptr);

                struct Nv12Push {
                    std::uint32_t width;
                    std::uint32_t height;
                } push{srcSlot.width, srcSlot.height};
                vkCmdPushConstants(
                    cmd, nv12PipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
                vkCmdDispatch(cmd, ((srcSlot.width + 1U) / 2U + 7U) / 8U, ((srcSlot.height + 1U) / 2U + 7U) / 8U, 1U);

                // FFmpeg transitions the input to the encode layout on its own queue.
                if (vkEndCommandBuffer(cmd) != VK_SUCCESS) {
                    discardFrame();
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkEndCommandBuffer failed");
                }

                const auto addSemaphore = [](auto& semaphores, VkSemaphore semaphore, std::uint64_t value) {
                    if (semaphore == VK_NULL_HANDLE || value == 0U) return;
                    semaphores.push_back(VkSemaphoreSubmitInfo{
                        .sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO,
                        .pNext = nullptr,
                        .semaphore = semaphore,
                        .value = value,
                        .stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                        .deviceIndex = 0U,
                    });
                };
                const VkSemaphore sem0 = reinterpret_cast<VkSemaphore>(acquired.sem0);
                const VkSemaphore sem1 = reinterpret_cast<VkSemaphore>(acquired.sem1);
                const bool sharedPlaneSemaphore = !acquired.multiplaneSingleImage && sem0 == sem1;
                const auto waitValue0 = sharedPlaneSemaphore ? std::max(acquired.semValue0, acquired.semValue1)
                                                             : acquired.semValue0;
                const std::uint64_t signalVal = task.assignedTimeline;
                const std::uint64_t newSemVal0 = waitValue0 + 1U;
                const std::uint64_t newSemVal1 = sharedPlaneSemaphore ? newSemVal0 : acquired.semValue1 + 1U;
                addSemaphore(waitSems, timelineSemaphore, srcSlot.lastSignalVal);
                addSemaphore(waitSems, sem0, waitValue0);
                addSemaphore(sigSems, timelineSemaphore, signalVal);
                addSemaphore(sigSems, sem0, newSemVal0);
                if (!acquired.multiplaneSingleImage && !sharedPlaneSemaphore) {
                    addSemaphore(waitSems, sem1, acquired.semValue1);
                    addSemaphore(sigSems, sem1, newSemVal1);
                }

                VkCommandBufferSubmitInfo cmdSub{};
                cmdSub.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
                cmdSub.commandBuffer = cmd;

                VkSubmitInfo2 submit2{};
                submit2.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submit2.waitSemaphoreInfoCount = static_cast<std::uint32_t>(waitSems.size());
                submit2.pWaitSemaphoreInfos = waitSems.empty() ? nullptr : waitSems.data();
                submit2.commandBufferInfoCount = 1;
                submit2.pCommandBufferInfos = &cmdSub;
                submit2.signalSemaphoreInfoCount = static_cast<std::uint32_t>(sigSems.size());
                submit2.pSignalSemaphoreInfos = sigSems.data();

                if (vkQueueSubmit2(graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    discardFrame();
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkQueueSubmit2 failed");
                }

                // Retire the submitted work even if publishing the frame to FFmpeg fails.
                srcSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                stampSignal(srcSlot, signalVal);
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.descPool = nv12DescPool;
                ret.descSet = descSet;
                retireQueue.push_back(std::move(ret));
                task.target = {};

                ffmpegCtx->commitNv12Frame(
                    task.videoEncoder.sessionId,
                    acquired,
                    VK_IMAGE_LAYOUT_GENERAL,
                    VK_IMAGE_LAYOUT_GENERAL,
                    newSemVal0,
                    newSemVal1);
                break;
            }
            case Impl::PendingTask::Kind::PresentWindow: {
                throttleRetireQueue();
                auto& ws = getPresentWindowSlot(task.presentWindow);
                if (ws.closedByUser) {
                    signalTimelineEmpty(task.assignedTimeline);
                    break;
                }
                auto& srcSlot = getImageSlot(task.target);
                if (grContext) {
                    grContext->flushAndSubmit(GrSyncCpu::kNo);
                }

                if (ws.needsRecreate || ws.swapchain == VK_NULL_HANDLE) {
                    vkDeviceWaitIdle(device);
                    createSwapchainResources(ws);
                    ws.needsRecreate = false;
                }
                if (ws.swapchain == VK_NULL_HANDLE || ws.swapchainImages.empty() ||
                    ws.imageAvailableSems.empty()) {
                    signalTimelineEmpty(task.assignedTimeline);
                    break;
                }

                const std::size_t syncIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                if (syncIdx < ws.syncSlotTimelines.size() && ws.syncSlotTimelines[syncIdx] > 0) {
                    waitTimelineCounter(ws.syncSlotTimelines[syncIdx]);
                }
                VkSemaphore imgAvailSem = ws.imageAvailableSems[syncIdx];
                std::uint32_t imgIdx = 0;
                VkResult acqRes = vkAcquireNextImageKHR(
                    device, ws.swapchain, UINT64_MAX, imgAvailSem, VK_NULL_HANDLE, &imgIdx);
                if (acqRes == VK_ERROR_OUT_OF_DATE_KHR) {
                    vkDeviceWaitIdle(device);
                    createSwapchainResources(ws);
                    ws.needsRecreate = false;
                    if (ws.swapchain == VK_NULL_HANDLE || ws.swapchainImages.empty()) {
                        signalTimelineEmpty(task.assignedTimeline);
                        break;
                    }
                    const std::size_t retryIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                    imgAvailSem = ws.imageAvailableSems[retryIdx];
                    acqRes = vkAcquireNextImageKHR(
                        device, ws.swapchain, UINT64_MAX, imgAvailSem, VK_NULL_HANDLE, &imgIdx);
                }
                if (acqRes == VK_SUBOPTIMAL_KHR) {
                    ws.needsRecreate = true;
                } else if (acqRes != VK_SUCCESS) {
                    ws.needsRecreate = true;
                    signalTimelineEmpty(task.assignedTimeline);
                    break;
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(PresentWindow): vkAllocateCommandBuffers failed");
                }

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    throw std::runtime_error("GraphicsHub::submit(PresentWindow): vkBeginCommandBuffer failed");
                }

                std::array<VkImageMemoryBarrier2, 2> preBarriers{};
                preBarriers[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[0].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                preBarriers[0].srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
                preBarriers[0].dstStageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;
                preBarriers[0].dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
                preBarriers[0].oldLayout = srcSlot.layout;
                preBarriers[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                preBarriers[0].image = srcSlot.image;
                preBarriers[0].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                preBarriers[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[1].srcStageMask = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;
                preBarriers[1].srcAccessMask = 0;
                preBarriers[1].dstStageMask = VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT;
                preBarriers[1].dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
                preBarriers[1].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                preBarriers[1].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                preBarriers[1].image = ws.swapchainImages[imgIdx];
                preBarriers[1].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                VkDependencyInfo preDep{};
                preDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                preDep.imageMemoryBarrierCount = static_cast<std::uint32_t>(preBarriers.size());
                preDep.pImageMemoryBarriers = preBarriers.data();
                vkCmdPipelineBarrier2(cmd, &preDep);

                // Aspect-preserving contain rect (letterbox/pillarbox) to prevent non-uniform stretch on resize
                const std::int32_t dstW = static_cast<std::int32_t>(ws.swapchainExtent.width);
                const std::int32_t dstH = static_cast<std::int32_t>(ws.swapchainExtent.height);
                const double srcAspect = static_cast<double>(srcSlot.width) /
                                         static_cast<double>(std::max(1U, srcSlot.height));
                const double dstAspect = static_cast<double>(ws.swapchainExtent.width) /
                                         static_cast<double>(std::max(1U, ws.swapchainExtent.height));
                std::int32_t dstX0 = 0;
                std::int32_t dstY0 = 0;
                std::int32_t dstX1 = dstW;
                std::int32_t dstY1 = dstH;
                if (dstAspect > srcAspect) {
                    const std::int32_t scaledW = std::clamp<std::int32_t>(
                        static_cast<std::int32_t>(std::llround(static_cast<double>(dstH) * srcAspect)),
                        1, dstW);
                    dstX0 = (dstW - scaledW) / 2;
                    dstX1 = dstX0 + scaledW;
                } else if (dstAspect < srcAspect) {
                    const std::int32_t scaledH = std::clamp<std::int32_t>(
                        static_cast<std::int32_t>(std::llround(static_cast<double>(dstW) / srcAspect)),
                        1, dstH);
                    dstY0 = (dstH - scaledH) / 2;
                    dstY1 = dstY0 + scaledH;
                }
                if (dstX0 > 0 || dstY0 > 0 || dstX1 < dstW || dstY1 < dstH) {
                    const VkClearColorValue borderColor{{0.04f, 0.04f, 0.05f, 1.0f}};
                    const VkImageSubresourceRange clearRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    vkCmdClearColorImage(
                        cmd,
                        ws.swapchainImages[imgIdx],
                        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                        &borderColor,
                        1,
                        &clearRange);
                }

                VkImageBlit2 blitRegion{};
                blitRegion.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
                blitRegion.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                blitRegion.srcOffsets[0] = {0, 0, 0};
                blitRegion.srcOffsets[1] = {
                    static_cast<std::int32_t>(srcSlot.width),
                    static_cast<std::int32_t>(srcSlot.height),
                    1};
                blitRegion.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                blitRegion.dstOffsets[0] = {dstX0, dstY0, 0};
                blitRegion.dstOffsets[1] = {dstX1, dstY1, 1};

                VkBlitImageInfo2 blitInfo{};
                blitInfo.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
                blitInfo.srcImage = srcSlot.image;
                blitInfo.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                blitInfo.dstImage = ws.swapchainImages[imgIdx];
                blitInfo.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                blitInfo.regionCount = 1;
                blitInfo.pRegions = &blitRegion;
                blitInfo.filter = VK_FILTER_LINEAR;
                vkCmdBlitImage2(cmd, &blitInfo);

                srcSlot.layout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;

                VkImageMemoryBarrier2 postBarrier{};
                postBarrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                postBarrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT;
                postBarrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
                postBarrier.dstStageMask = VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT;
                postBarrier.dstAccessMask = 0;
                postBarrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                postBarrier.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
                postBarrier.image = ws.swapchainImages[imgIdx];
                postBarrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                VkDependencyInfo postDep{};
                postDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                postDep.imageMemoryBarrierCount = 1;
                postDep.pImageMemoryBarriers = &postBarrier;
                vkCmdPipelineBarrier2(cmd, &postDep);

                vkEndCommandBuffer(cmd);

                std::vector<VkSemaphoreSubmitInfo> waitSems;
                if (srcSlot.lastSignalVal > 0) {
                    VkSemaphoreSubmitInfo wsTimeline{};
                    wsTimeline.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    wsTimeline.semaphore = timelineSemaphore;
                    wsTimeline.value = srcSlot.lastSignalVal;
                    wsTimeline.stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;
                    waitSems.push_back(wsTimeline);
                }
                {
                    VkSemaphoreSubmitInfo wsImg{};
                    wsImg.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    wsImg.semaphore = imgAvailSem;
                    wsImg.stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;
                    waitSems.push_back(wsImg);
                }

                const std::uint64_t signalVal = task.assignedTimeline;
                VkSemaphore renderFinishedSem = ws.renderFinishedSems[imgIdx];
                std::array<VkSemaphoreSubmitInfo, 2> sigSems{};
                sigSems[0].sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                sigSems[0].semaphore = timelineSemaphore;
                sigSems[0].value = signalVal;
                sigSems[0].stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;

                sigSems[1].sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                sigSems[1].semaphore = renderFinishedSem;
                sigSems[1].stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;

                VkCommandBufferSubmitInfo cmdSub{};
                cmdSub.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
                cmdSub.commandBuffer = cmd;

                VkSubmitInfo2 submit2{};
                submit2.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submit2.waitSemaphoreInfoCount = static_cast<std::uint32_t>(waitSems.size());
                submit2.pWaitSemaphoreInfos = waitSems.data();
                submit2.commandBufferInfoCount = 1;
                submit2.pCommandBufferInfos = &cmdSub;
                submit2.signalSemaphoreInfoCount = static_cast<std::uint32_t>(sigSems.size());
                submit2.pSignalSemaphoreInfos = sigSems.data();

                if (vkQueueSubmit2(graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    throw std::runtime_error("GraphicsHub::submit(PresentWindow): vkQueueSubmit2 failed");
                }

                stampSignal(srcSlot, signalVal);
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                const std::size_t usedSyncIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                if (usedSyncIdx < ws.syncSlotTimelines.size()) {
                    ws.syncSlotTimelines[usedSyncIdx] = signalVal;
                }
                ws.frameSyncIndex = (ws.frameSyncIndex + 1U) % ws.imageAvailableSems.size();

                VkPresentInfoKHR presInfo{};
                presInfo.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
                presInfo.waitSemaphoreCount = 1;
                presInfo.pWaitSemaphores = &renderFinishedSem;
                presInfo.swapchainCount = 1;
                presInfo.pSwapchains = &ws.swapchain;
                presInfo.pImageIndices = &imgIdx;

                const VkResult presRes = vkQueuePresentKHR(graphicsQueue, &presInfo);
                if (presRes == VK_ERROR_OUT_OF_DATE_KHR || presRes == VK_SUBOPTIMAL_KHR) {
                    ws.needsRecreate = true;
                }

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::DrawImGui: {
                auto& ws = getPresentWindowSlot(task.presentWindow);
                auto& dstSlot = getImageSlot(task.target);
                const std::uint8_t effectiveMsaa = clampMsaaSamples(task.msaaSamples);
                const VkSampleCountFlagBits vkSamples = toVkSampleCount(effectiveMsaa);
                const bool useMsaa = (effectiveMsaa > 1U);

                if (imguiRenderPass != VK_NULL_HANDLE && imguiMsaaSamples != effectiveMsaa) {
                    if (lastSubmittedSignal > 0U) {
                        waitTimelineCounter(lastSubmittedSignal);
                    }
                    if (imguiInitialized) {
                        ImGui_ImplVulkan_Shutdown();
                        ImGui_ImplSDL3_Shutdown();
                        ImGui::DestroyContext();
                        imguiInitialized = false;
                        imguiWindow = nullptr;
                    }
                    vkDestroyRenderPass(device, imguiRenderPass, nullptr);
                    imguiRenderPass = VK_NULL_HANDLE;
                    imguiMsaaSamples = 0U;
                }

                if (imguiRenderPass == VK_NULL_HANDLE) {
                    VkAttachmentDescription atts[2]{};
                    atts[0].format = VK_FORMAT_R8G8B8A8_UNORM;
                    atts[0].samples = vkSamples;
                    atts[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                    atts[0].storeOp = useMsaa ? VK_ATTACHMENT_STORE_OP_DONT_CARE : VK_ATTACHMENT_STORE_OP_STORE;
                    atts[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
                    atts[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
                    atts[0].initialLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    atts[0].finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;

                    atts[1].format = VK_FORMAT_R8G8B8A8_UNORM;
                    atts[1].samples = VK_SAMPLE_COUNT_1_BIT;
                    atts[1].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
                    atts[1].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                    atts[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
                    atts[1].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
                    atts[1].initialLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    atts[1].finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;

                    VkAttachmentReference colorRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
                    VkAttachmentReference resolveRef{1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
                    VkSubpassDescription subpass{};
                    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
                    subpass.colorAttachmentCount = 1;
                    subpass.pColorAttachments = &colorRef;
                    subpass.pResolveAttachments = useMsaa ? &resolveRef : nullptr;

                    VkRenderPassCreateInfo rpInfo{};
                    rpInfo.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
                    rpInfo.attachmentCount = useMsaa ? 2U : 1U;
                    rpInfo.pAttachments = atts;
                    rpInfo.subpassCount = 1;
                    rpInfo.pSubpasses = &subpass;
                    if (vkCreateRenderPass(device, &rpInfo, nullptr, &imguiRenderPass) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateRenderPass failed");
                    }
                    imguiMsaaSamples = effectiveMsaa;
                }

                if (!imguiInitialized) {
                    IMGUI_CHECKVERSION();
                    ImGui::CreateContext();
                    ImGui::StyleColorsDark();
                    ImGui_ImplSDL3_InitForVulkan(ws.sdlWindow);

                    ImGui_ImplVulkan_InitInfo initInfo{};
                    initInfo.ApiVersion = vulkanApiVersion;
                    initInfo.Instance = instance;
                    initInfo.PhysicalDevice = physicalDevice;
                    initInfo.Device = device;
                    initInfo.QueueFamily = graphicsQueueFamily;
                    initInfo.Queue = graphicsQueue;
                    initInfo.DescriptorPoolSize = 64;
                    initInfo.MinImageCount = 2;
                    initInfo.ImageCount = 2;
                    initInfo.PipelineInfoMain.RenderPass = imguiRenderPass;
                    initInfo.PipelineInfoMain.MSAASamples = vkSamples;
                    if (!ImGui_ImplVulkan_Init(&initInfo)) {
                        throw std::runtime_error("GraphicsHub::submit(DrawImGui): ImGui_ImplVulkan_Init failed");
                    }
                    imguiInitialized = true;
                    imguiWindow = ws.sdlWindow;
                } else if (imguiWindow != ws.sdlWindow) {
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): ImGui context is bound to a different PresentWindow");
                }

                ImGui_ImplVulkan_NewFrame();
                ImGui_ImplSDL3_NewFrame();
                ImGui::GetIO().DisplaySize = ImVec2(static_cast<float>(dstSlot.width),
                                                    static_cast<float>(dstSlot.height));
                ImGui::NewFrame();
                if (task.imGuiCallback) {
                    task.imGuiCallback();
                }
                ImGui::Render();

                throttleRetireQueue();
                GpuImageHandle msaaHandle{};
                Impl::ImageSlot* msaaSlot = nullptr;
                VkImageView msaaView = VK_NULL_HANDLE;
                if (useMsaa) {
                    msaaHandle = acquirePooledMsaaImage(dstSlot.width, dstSlot.height, effectiveMsaa, false);
                    msaaSlot = &getImageSlot(msaaHandle);
                    msaaView = getOrCreateImageColorView(*msaaSlot);
                }

                VkImageView dstView = getOrCreateImageColorView(dstSlot);

                VkImageView fbAtts[2]{useMsaa ? msaaView : dstView, dstView};
                VkFramebufferCreateInfo fbInfo{};
                fbInfo.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
                fbInfo.renderPass = imguiRenderPass;
                fbInfo.attachmentCount = useMsaa ? 2U : 1U;
                fbInfo.pAttachments = fbAtts;
                fbInfo.width = dstSlot.width;
                fbInfo.height = dstSlot.height;
                fbInfo.layers = 1;
                VkFramebuffer fb = VK_NULL_HANDLE;
                if (vkCreateFramebuffer(device, &fbInfo, nullptr, &fb) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateFramebuffer failed");
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    vkDestroyFramebuffer(device, fb, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkAllocateCommandBuffers failed");
                }

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkDestroyFramebuffer(device, fb, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkBeginCommandBuffer failed");
                }

                std::vector<VkImageMemoryBarrier2> preBarriers;
                if (dstSlot.layout != VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL) {
                    VkImageMemoryBarrier2 pre{};
                    pre.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    pre.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    pre.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                    pre.dstStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                    pre.dstAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                    pre.oldLayout = dstSlot.layout;
                    pre.newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    pre.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    pre.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    pre.image = dstSlot.image;
                    pre.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    preBarriers.push_back(pre);
                }
                if (useMsaa && msaaSlot->layout != VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL) {
                    VkImageMemoryBarrier2 pre{};
                    pre.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    pre.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    pre.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                    pre.dstStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                    pre.dstAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                    pre.oldLayout = msaaSlot->layout;
                    pre.newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    pre.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    pre.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    pre.image = msaaSlot->image;
                    pre.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    preBarriers.push_back(pre);
                }
                if (!preBarriers.empty()) {
                    VkDependencyInfo dep{};
                    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(preBarriers.size());
                    dep.pImageMemoryBarriers = preBarriers.data();
                    vkCmdPipelineBarrier2(cmd, &dep);
                }

                VkClearValue clearVal{};
                clearVal.color = {{0.0f, 0.0f, 0.0f, 0.0f}};
                VkRenderPassBeginInfo rpBegin{};
                rpBegin.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
                rpBegin.renderPass = imguiRenderPass;
                rpBegin.framebuffer = fb;
                rpBegin.renderArea = {{0, 0}, {dstSlot.width, dstSlot.height}};
                rpBegin.clearValueCount = 1;
                rpBegin.pClearValues = &clearVal;
                vkCmdBeginRenderPass(cmd, &rpBegin, VK_SUBPASS_CONTENTS_INLINE);
                ImGui_ImplVulkan_RenderDrawData(ImGui::GetDrawData(), cmd);
                vkCmdEndRenderPass(cmd);

                VkImageMemoryBarrier2 post{};
                post.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                post.srcStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                post.srcAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                post.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                post.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT;
                post.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                post.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                post.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.image = dstSlot.image;
                post.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                VkDependencyInfo postDep{};
                postDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                postDep.imageMemoryBarrierCount = 1;
                postDep.pImageMemoryBarriers = &post;
                vkCmdPipelineBarrier2(cmd, &postDep);
                vkEndCommandBuffer(cmd);

                const std::uint64_t signalVal = task.assignedTimeline;
                VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, cmd, 0};
                VkSemaphoreSubmitInfo sigInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                VkSubmitInfo2 submitInfo{};
                submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submitInfo.commandBufferInfoCount = 1;
                submitInfo.pCommandBufferInfos = &cmdInfo;
                submitInfo.signalSemaphoreInfoCount = 1;
                submitInfo.pSignalSemaphoreInfos = &sigInfo;
                if (vkQueueSubmit2(graphicsQueue, 1, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkDestroyFramebuffer(device, fb, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkQueueSubmit2 failed");
                }

                dstSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                stampSignal(dstSlot, signalVal);
                if (useMsaa) {
                    msaaSlot->layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    stampSignal(*msaaSlot, signalVal);
                }
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.fb = fb;
                retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::RenderVector3D: {
                throttleRetireQueue();
                auto& dstSlot = getImageSlot(task.target);
                const auto& vpPayload = task.vectorPayload;
                const std::uint8_t effectiveMsaa = clampMsaaSamples(task.msaaSamples);
                const VkSampleCountFlagBits vkSamples = toVkSampleCount(effectiveMsaa);
                const bool useMsaa = (effectiveMsaa > 1U);

                Impl::RetiredGpuResources ret{};
                std::vector<std::size_t> leasedBuffers;
                const auto discard = [this, &leasedBuffers](Impl::RetiredGpuResources* resources) noexcept {
                    if (resources->cmd != VK_NULL_HANDLE) {
                        vkFreeCommandBuffers(device, commandPool, 1, &resources->cmd);
                    }
                    for (std::size_t idx : leasedBuffers) {
                        releasePooledHostBuffer(idx, 0U);
                    }
                    leasedBuffers.clear();
                };
                std::unique_ptr<Impl::RetiredGpuResources, decltype(discard)> unsubmitted(&ret, discard);

                GpuImageHandle msaaHandle{};
                Impl::ImageSlot* msaaSlot = nullptr;
                VkImage renderColorImage = dstSlot.image;
                VkImage renderDepthImage = VK_NULL_HANDLE;
                if (useMsaa) {
                    msaaHandle = acquirePooledMsaaImage(dstSlot.width, dstSlot.height, effectiveMsaa, true);
                    msaaSlot = &getImageSlot(msaaHandle);
                    renderColorImage = msaaSlot->image;
                    renderDepthImage = msaaSlot->depthImage;
                } else {
                    if (dstSlot.depthImage == VK_NULL_HANDLE) {
                        VkImageCreateInfo depthInfo{};
                        depthInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
                        depthInfo.imageType = VK_IMAGE_TYPE_2D;
                        depthInfo.format = VK_FORMAT_D32_SFLOAT;
                        depthInfo.extent = {dstSlot.width, dstSlot.height, 1};
                        depthInfo.mipLevels = 1;
                        depthInfo.arrayLayers = 1;
                        depthInfo.samples = VK_SAMPLE_COUNT_1_BIT;
                        depthInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
                        depthInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
                        depthInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
                        depthInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                        if (detail::vma::createImage(allocator, &depthInfo, &dstSlot.depthImage, &dstSlot.depthAllocation) != VK_SUCCESS) {
                            throw std::runtime_error("GraphicsHub::submit(RenderVector3D): failed to create depth image");
                        }
                    }
                    renderDepthImage = dstSlot.depthImage;
                }

                VkImageView colorView = useMsaa ? getOrCreateImageColorView(*msaaSlot) : getOrCreateImageColorView(dstSlot);
                VkImageView resolveView = useMsaa ? getOrCreateImageColorView(dstSlot) : VK_NULL_HANDLE;
                VkImageView depthView = useMsaa ? getOrCreateImageDepthView(*msaaSlot) : getOrCreateImageDepthView(dstSlot);

                const std::uint64_t signalVal = task.assignedTimeline;
                ret.signalValue = signalVal;

                auto uploadBdaBuffer = [&](const void* src, std::size_t bytes) -> VkDeviceAddress {
                    constexpr VkBufferUsageFlags bdaUsage =
                        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
                    VkBuffer buf = VK_NULL_HANDLE;
                    void* alloc = nullptr;
                    VkDeviceAddress addr = 0;
                    const std::size_t slotIdx = acquirePooledHostBuffer(
                        std::max<std::size_t>(16U, bytes), bdaUsage, buf, alloc, addr);
                    leasedBuffers.push_back(slotIdx);
                    if (bytes > 0 && src != nullptr) {
                        void* mapped = nullptr;
                        if (detail::vma::mapMemory(allocator, alloc, &mapped) != VK_SUCCESS) {
                            throw std::runtime_error("GraphicsHub::submit(RenderVector3D): mapMemory failed");
                        }
                        std::memcpy(mapped, src, bytes);
                        detail::vma::flushAllocation(allocator, alloc, 0, bytes);
                        detail::vma::unmapMemory(allocator, alloc);
                    }
                    return addr;
                };

                const VkDeviceAddress lightsAddr = vpPayload.lights.empty()
                    ? 0ULL
                    : uploadBdaBuffer(vpPayload.lights.data(), vpPayload.lights.size() * sizeof(float));

                struct GpuBatchDraw {
                    Impl::PendingTask::VectorBatch::Kind kind;
                    stucanvas::art::VectorArtNode art;
                    stucanvas::art::CustomShaderArtNode customArt;
                    VkDeviceAddress dataAddr{0};
                    VkDeviceAddress idxAddr{0};
                    VkDeviceAddress pathInput{0};
                    VkDeviceAddress strokeAddr{0};
                    const Impl::PendingTask::VectorBatch* path{nullptr};
                    std::uint32_t count{0};
                };
                std::vector<GpuBatchDraw> draws;
                draws.reserve(vpPayload.batches.size());
                for (const auto& b : vpPayload.batches) {
                    GpuBatchDraw d{};
                    d.kind = b.kind;
                    d.art = b.art;
                    d.customArt = b.customArt;
                    d.count = b.count;
                    if (b.kind == Impl::PendingTask::VectorBatch::Kind::Path) {
                        constexpr auto kind = Impl::PendingTask::VectorBatch::Kind::Lines;
                        if (b.count > 262140U) throw std::length_error("Vector path exceeds compute dispatch limit");
                        d.path = &b;
                        d.pathInput = uploadBdaBuffer(b.data.data(), b.data.size() * sizeof(float));
                        d.count = 16U * b.count;
                        const auto edgeBytes = static_cast<std::size_t>(d.count) * 16U * sizeof(float);
                        d.dataAddr = uploadBdaBuffer(nullptr, edgeBytes);
                        if (b.strokeProgress > 0.0f && b.strokeProgress < 1.0f && b.art.primaryColor[3] > 0.0f && b.art.strokeWidthPx > 0.0f) {
                            d.strokeAddr = uploadBdaBuffer(nullptr, edgeBytes);
                        }
                        d.kind = kind;
                    } else if (b.kind == Impl::PendingTask::VectorBatch::Kind::Points && b.count > 1U && b.data.size() >= b.count * 4U) {
                        struct PtDepth {
                            std::uint32_t idx;
                            float ndcZ;
                        };
                        std::vector<PtDepth> order(b.count);
                        const auto& m = vpPayload.vp;
                        for (std::uint32_t i = 0; i < b.count; ++i) {
                            const float x = b.data[i * 4U + 0U];
                            const float y = b.data[i * 4U + 1U];
                            const float z = b.data[i * 4U + 2U];
                            const float cz = m[2] * x + m[6] * y + m[10] * z + m[14];
                            const float cw = m[3] * x + m[7] * y + m[11] * z + m[15];
                            order[i] = {i, cz / std::max(1e-5f, cw)};
                        }
                        std::sort(order.begin(), order.end(), [](const PtDepth& a, const PtDepth& c) {
                            return a.ndcZ > c.ndcZ;
                        });
                        std::vector<float> sorted(b.count * 4U);
                        for (std::uint32_t i = 0; i < b.count; ++i) {
                            const std::uint32_t src = order[i].idx;
                            std::memcpy(&sorted[i * 4U], &b.data[src * 4U], 4U * sizeof(float));
                        }
                        d.dataAddr = uploadBdaBuffer(sorted.data(), sorted.size() * sizeof(float));
                    } else {
                        d.dataAddr = uploadBdaBuffer(b.data.data(), b.data.size() * sizeof(float));
                    }
                    if (!b.indices.empty()) {
                        d.idxAddr = uploadBdaBuffer(b.indices.data(), b.indices.size() * sizeof(std::uint32_t));
                    }
                    draws.push_back(d);
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkAllocateCommandBuffers failed");
                }
                ret.cmd = cmd;

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkBeginCommandBuffer failed");
                }

                bool sampledPaths = false;
                for (const auto& d : draws) {
                    if (!d.path) continue;
                    const auto stage = VK_SHADER_STAGE_COMPUTE_BIT;
                    if (!sampledPaths) pfnCmdBindShaders(cmd, 1, &stage, &vectorPathSample);
                    sampledPaths = true;
                    struct SamplePush { VkDeviceAddress src, dst, strokeDst; std::uint32_t count; float progress; };
                    static_assert(sizeof(SamplePush) == 32);
                    const SamplePush pc{d.pathInput, d.dataAddr, d.strokeAddr, d.path->count,
                                        d.strokeAddr ? d.path->strokeProgress : 1.0f};
                    vkCmdPushConstants(cmd, vectorPathSampleLayout, stage, 0, sizeof(pc), &pc);
                    vkCmdDispatch(cmd, d.strokeAddr ? 1U : (d.count + 63U) / 64U, 1, 1);
                }
                if (sampledPaths) {
                    VkMemoryBarrier2 barrier{};
                    barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
                    barrier.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
                    barrier.dstStageMask = VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
                    barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
                    VkDependencyInfo dependency{};
                    dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dependency.memoryBarrierCount = 1;
                    dependency.pMemoryBarriers = &barrier;
                    vkCmdPipelineBarrier2(cmd, &dependency);
                }

                VkImageMemoryBarrier2 preBarriers[3]{};
                std::uint32_t preBarrierCount = 2U;
                preBarriers[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[0].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                preBarriers[0].srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                preBarriers[0].dstStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                preBarriers[0].dstAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                preBarriers[0].oldLayout = useMsaa ? msaaSlot->layout : dstSlot.layout;
                preBarriers[0].newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                preBarriers[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[0].image = renderColorImage;
                preBarriers[0].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                preBarriers[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[1].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                preBarriers[1].srcAccessMask = 0;
                preBarriers[1].dstStageMask = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
                preBarriers[1].dstAccessMask = VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
                preBarriers[1].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                preBarriers[1].newLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
                preBarriers[1].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[1].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[1].image = renderDepthImage;
                preBarriers[1].subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};

                if (useMsaa) {
                    preBarriers[2].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    preBarriers[2].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    preBarriers[2].srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                    preBarriers[2].dstStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                    preBarriers[2].dstAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                    preBarriers[2].oldLayout = dstSlot.layout;
                    preBarriers[2].newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    preBarriers[2].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    preBarriers[2].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    preBarriers[2].image = dstSlot.image;
                    preBarriers[2].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    preBarrierCount = 3U;
                }

                VkDependencyInfo preDep{};
                preDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                preDep.imageMemoryBarrierCount = preBarrierCount;
                preDep.pImageMemoryBarriers = preBarriers;
                vkCmdPipelineBarrier2(cmd, &preDep);

                VkRenderingAttachmentInfo colorAtt{};
                colorAtt.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                colorAtt.imageView = colorView;
                colorAtt.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                colorAtt.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                colorAtt.storeOp = useMsaa ? VK_ATTACHMENT_STORE_OP_DONT_CARE : VK_ATTACHMENT_STORE_OP_STORE;
                if (useMsaa) {
                    colorAtt.resolveMode = VK_RESOLVE_MODE_AVERAGE_BIT;
                    colorAtt.resolveImageView = resolveView;
                    colorAtt.resolveImageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                }
                colorAtt.clearValue.color.float32[0] = vpPayload.clearColor[0];
                colorAtt.clearValue.color.float32[1] = vpPayload.clearColor[1];
                colorAtt.clearValue.color.float32[2] = vpPayload.clearColor[2];
                colorAtt.clearValue.color.float32[3] = vpPayload.clearColor[3];

                VkRenderingAttachmentInfo depthAtt{};
                depthAtt.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                depthAtt.imageView = depthView;
                depthAtt.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
                depthAtt.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                depthAtt.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
                depthAtt.clearValue.depthStencil.depth = 1.0f;

                VkRenderingInfo renderInfo{};
                renderInfo.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
                renderInfo.renderArea = {{0, 0}, {dstSlot.width, dstSlot.height}};
                renderInfo.layerCount = 1;
                renderInfo.colorAttachmentCount = 1;
                renderInfo.pColorAttachments = &colorAtt;
                renderInfo.pDepthAttachment = &depthAtt;
                vkCmdBeginRendering(cmd, &renderInfo);

                VkViewport viewport{0.0f, 0.0f, static_cast<float>(dstSlot.width), static_cast<float>(dstSlot.height), 0.0f, 1.0f};
                VkRect2D scissor{{0, 0}, {dstSlot.width, dstSlot.height}};
                vkCmdSetViewportWithCount(cmd, 1, &viewport);
                vkCmdSetScissorWithCount(cmd, 1, &scissor);
                vkCmdSetRasterizerDiscardEnable(cmd, VK_FALSE);
                vkCmdSetPrimitiveTopology(cmd, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST);
                vkCmdSetPrimitiveRestartEnable(cmd, VK_FALSE);
                vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
                vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);
                vkCmdSetDepthBiasEnable(cmd, VK_FALSE);
                vkCmdSetStencilTestEnable(cmd, VK_FALSE);
                if (pfnCmdSetPolygonModeEXT) pfnCmdSetPolygonModeEXT(cmd, VK_POLYGON_MODE_FILL);
                if (pfnCmdSetRasterizationSamplesEXT) pfnCmdSetRasterizationSamplesEXT(cmd, vkSamples);
                const VkSampleMask sampleMask = (1U << effectiveMsaa) - 1U;
                if (pfnCmdSetSampleMaskEXT) pfnCmdSetSampleMaskEXT(cmd, vkSamples, &sampleMask);
                if (pfnCmdSetAlphaToCoverageEnableEXT) pfnCmdSetAlphaToCoverageEnableEXT(cmd, VK_FALSE);
                if (pfnCmdSetVertexInputEXT) pfnCmdSetVertexInputEXT(cmd, 0, nullptr, 0, nullptr);

                const VkBool32 blendOn = VK_TRUE;
                if (pfnCmdSetColorBlendEnableEXT) pfnCmdSetColorBlendEnableEXT(cmd, 0, 1, &blendOn);
                VkColorBlendEquationEXT blendEq{};
                blendEq.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
                blendEq.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
                blendEq.colorBlendOp = VK_BLEND_OP_ADD;
                blendEq.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
                blendEq.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
                blendEq.alphaBlendOp = VK_BLEND_OP_ADD;
                if (pfnCmdSetColorBlendEquationEXT) pfnCmdSetColorBlendEquationEXT(cmd, 0, 1, &blendEq);
                const VkColorComponentFlags rgbaMask =
                    VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
                if (pfnCmdSetColorWriteMaskEXT) pfnCmdSetColorWriteMaskEXT(cmd, 0, 1, &rgbaMask);

                const VkShaderStageFlagBits allStages[5]{
                    VK_SHADER_STAGE_VERTEX_BIT,
                    VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT,
                    VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT,
                    VK_SHADER_STAGE_GEOMETRY_BIT,
                    VK_SHADER_STAGE_FRAGMENT_BIT,
                };

                for (const auto& d : draws) {
                    if (d.path && d.path->hasPathFill) {
                        const auto& p = *d.path;
                        struct FillPush {
                            std::array<float, 16> vp;
                            std::array<float, 4> color, origin, u, v, bounds;
                            VkDeviceAddress edges;
                            std::uint32_t count, fillRule;
                        };
                        static_assert(sizeof(FillPush) == 160);
                        const FillPush pc{vpPayload.vp, p.pathFill, p.pathOrigin, p.pathU, p.pathV, p.pathBounds,
                                          d.dataAddr, d.count, p.pathFillRule};
                        const VkShaderEXT shaders[5]{vectorPathFillVert, VK_NULL_HANDLE, VK_NULL_HANDLE,
                                                      VK_NULL_HANDLE, vectorPathFillFrag};
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);
                        vkCmdSetDepthTestEnable(cmd, VK_TRUE);
                        vkCmdSetDepthWriteEnable(cmd, VK_FALSE);
                        vkCmdSetDepthCompareOp(cmd, VK_COMPARE_OP_LESS_OR_EQUAL);
                        vkCmdPushConstants(cmd, vectorPipeLayout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, 6, 1, 0, 0);
                    }
                    if (d.path && (d.path->strokeProgress <= 0 || d.art.primaryColor[3] == 0 || d.art.strokeWidthPx <= 0)) continue;
                    const bool isSdf = (d.kind == Impl::PendingTask::VectorBatch::Kind::Points ||
                                        d.kind == Impl::PendingTask::VectorBatch::Kind::Lines);
                    const bool isCustom = (d.kind == Impl::PendingTask::VectorBatch::Kind::CustomMesh);
                    const bool depthTestOn = isCustom ? d.customArt.depthTest : d.art.depthTest;
                    const bool depthWriteOn = isCustom ? d.customArt.depthWrite : (!isSdf && d.art.depthWrite);
                    vkCmdSetDepthTestEnable(cmd, depthTestOn ? VK_TRUE : VK_FALSE);
                    vkCmdSetDepthWriteEnable(cmd, depthWriteOn ? VK_TRUE : VK_FALSE);
                    vkCmdSetDepthCompareOp(cmd, VK_COMPARE_OP_LESS_OR_EQUAL);

                    if (d.kind == Impl::PendingTask::VectorBatch::Kind::Points ||
                        d.kind == Impl::PendingTask::VectorBatch::Kind::Lines) {
                        const bool isPts = (d.kind == Impl::PendingTask::VectorBatch::Kind::Points);
                        const VkShaderEXT shaders[5]{
                            isPts ? vectorPointVert : vectorLineVert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            isPts ? vectorPointFrag : vectorLineFrag,
                        };
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) SdfPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 4> accent;
                            float vw;
                            float vh;
                            float radiusOrHalfW;
                            float aaFeather;
                            float glow;
                            std::uint32_t colorMode;
                            std::uint32_t styleMode;
                            float outlineWidthPx;
                            float dashPeriodPx;
                            float dashDuty;
                            float dashPhase;
                            float ringThickness;
                            float pulsePhase;
                            float pulseWidth;
                            float pulseIntensity;
                            float pad0;
                            VkDeviceAddress ptr;
                            VkDeviceAddress lights;
                            std::array<float, 3> ambientColorLinearRgb;
                            std::uint32_t lightCount;
                            std::uint32_t shadingMode;
                            float emissiveIntensity;
                            float ambientStrength;
                            float diffuseStrength;
                        } pc{};
                        static_assert(sizeof(SdfPc) == 224);
                        pc.vp = vpPayload.vp;
                        pc.primary = d.art.primaryColor;
                        pc.secondary = d.art.secondaryColor;
                        pc.accent = d.art.accentColor;
                        pc.vw = static_cast<float>(dstSlot.width);
                        pc.vh = static_cast<float>(dstSlot.height);
                        pc.radiusOrHalfW = isPts ? std::max(0.5f, d.art.strokeWidthPx)
                            : (d.path ? d.art.strokeWidthPx * 0.5f : std::max(0.5f, d.art.strokeWidthPx * 0.5f));
                        pc.pad0 = d.path ? 1.0f + static_cast<float>(d.path->strokeCap) : 0.0f;
                        pc.aaFeather = std::max(0.5f, d.art.aaFeatherPx);
                        pc.glow = d.art.glowIntensity;
                        pc.colorMode = static_cast<std::uint32_t>(d.art.colorMode);
                        pc.styleMode = isPts
                            ? (static_cast<std::uint32_t>(d.art.pointShape) | (d.art.enableLighting ? 0x100U : 0U))
                            : static_cast<std::uint32_t>(d.art.linePattern);
                        pc.outlineWidthPx = std::max(0.0f, d.art.outlineWidthPx);
                        pc.dashPeriodPx = d.art.dashPeriodPx;
                        pc.dashDuty = d.art.dashDuty;
                        pc.dashPhase = d.art.dashPhase;
                        pc.ringThickness = d.art.ringThicknessRatio;
                        pc.pulsePhase = d.art.pulsePhase;
                        pc.pulseWidth = d.art.pulseWidth;
                        pc.pulseIntensity = d.art.pulseIntensity;
                        pc.ptr = d.strokeAddr ? d.strokeAddr : d.dataAddr;
                        pc.lights = lightsAddr;
                        pc.ambientColorLinearRgb = vpPayload.ambientColorLinearRgb;
                        pc.lightCount = vpPayload.lightCount;
                        pc.shadingMode = d.art.enableLighting ? static_cast<std::uint32_t>(d.art.shadingMode) : 2U;
                        pc.emissiveIntensity = d.art.emissiveIntensity;
                        pc.ambientStrength = d.art.ambientStrength;
                        pc.diffuseStrength = d.art.diffuseStrength;
                        vkCmdPushConstants(cmd, vectorPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, isPts ? 3U : 6U, d.count, 0, 0);
                    } else if (d.kind == Impl::PendingTask::VectorBatch::Kind::Mesh) {
                        const VkShaderEXT shaders[5]{
                            vectorMeshVert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            vectorMeshFrag,
                        };
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) MeshPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 4> accent;
                            std::array<float, 3> camPos;
                            float ambient;
                            std::array<float, 3> ambientColorLinearRgb;
                            float diffuse;
                            float specular;
                            float shininess;
                            std::uint32_t colorMode;
                            std::uint32_t shadingMode;
                            std::uint32_t flags;
                            float fresnelStrength;
                            float fresnelPower;
                            float gridScale;
                            float emissiveIntensity;
                            float backlightWrap;
                            float contourSpacing;
                            float contourWidthPx;
                            std::uint32_t lightCount;
                            std::uint32_t pad0;
                            VkDeviceAddress vertices;
                            VkDeviceAddress indices;
                            VkDeviceAddress lights;
                        } pc{};
                        static_assert(sizeof(MeshPc) == 224);
                        pc.vp = vpPayload.vp;
                        pc.primary = d.art.primaryColor;
                        pc.secondary = d.art.secondaryColor;
                        pc.accent = d.art.accentColor;
                        pc.camPos = vpPayload.camPos;
                        pc.ambient = d.art.ambientStrength;
                        pc.ambientColorLinearRgb = vpPayload.ambientColorLinearRgb;
                        pc.diffuse = d.art.diffuseStrength;
                        pc.specular = d.art.specularStrength;
                        pc.shininess = d.art.shininess;
                        pc.colorMode = static_cast<std::uint32_t>(d.art.colorMode);
                        pc.shadingMode = d.art.enableLighting ? static_cast<std::uint32_t>(d.art.shadingMode) : 2U;
                        pc.flags = (d.art.wireframeOverlay ? 1U : 0U)
                                 | (d.art.contourLines ? 2U : 0U)
                                 | (d.art.flatShading ? 4U : 0U);
                        pc.fresnelStrength = d.art.fresnelStrength;
                        pc.fresnelPower = d.art.fresnelPower;
                        pc.gridScale = d.art.gridScale;
                        pc.emissiveIntensity = d.art.emissiveIntensity;
                        pc.backlightWrap = d.art.backlightWrap;
                        pc.contourSpacing = d.art.contourSpacingMeters;
                        pc.contourWidthPx = d.art.contourLineWidthPx;
                        pc.lightCount = vpPayload.lightCount;
                        pc.vertices = d.dataAddr;
                        pc.indices = d.idxAddr;
                        pc.lights = lightsAddr;
                        vkCmdPushConstants(cmd, vectorPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, d.count, 1, 0, 0);
                    } else {
                        const auto pair = getOrCompileCustomSlangShader(d.customArt);
                        const VkShaderEXT shaders[5]{
                            pair.vert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            pair.frag,
                        };
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) CustomMeshPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 4> params0;
                            std::array<float, 4> params1;
                            std::array<float, 3> camPos;
                            float timeSec;
                            std::array<float, 3> ambientColorLinearRgb;
                            std::uint32_t lightCount;
                            VkDeviceAddress vertices;
                            VkDeviceAddress indices;
                            VkDeviceAddress lights;
                            std::uint32_t pad0;
                            std::uint32_t pad1;
                        } pc{};
                        static_assert(sizeof(CustomMeshPc) == 192);
                        pc.vp = vpPayload.vp;
                        pc.primary = d.customArt.primaryColor;
                        pc.secondary = d.customArt.secondaryColor;
                        pc.params0 = {d.customArt.params[0], d.customArt.params[1], d.customArt.params[2], d.customArt.params[3]};
                        pc.params1 = {d.customArt.params[4], d.customArt.params[5], d.customArt.params[6], d.customArt.params[7]};
                        pc.camPos = vpPayload.camPos;
                        pc.timeSec = d.customArt.timeSec;
                        pc.ambientColorLinearRgb = vpPayload.ambientColorLinearRgb;
                        pc.lightCount = vpPayload.lightCount;
                        pc.vertices = d.dataAddr;
                        pc.indices = d.idxAddr;
                        pc.lights = lightsAddr;
                        vkCmdPushConstants(cmd, vectorPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, d.count, 1, 0, 0);
                    }
                }

                vkCmdEndRendering(cmd);

                VkImageMemoryBarrier2 post{};
                post.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                post.srcStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                post.srcAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                post.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                post.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT;
                post.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                post.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                post.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.image = dstSlot.image;
                post.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                VkDependencyInfo postDep{};
                postDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                postDep.imageMemoryBarrierCount = 1;
                postDep.pImageMemoryBarriers = &post;
                vkCmdPipelineBarrier2(cmd, &postDep);
                if (vkEndCommandBuffer(cmd) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkEndCommandBuffer failed");
                }

                VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, cmd, 0};
                VkSemaphoreSubmitInfo sigInfo{
                    VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                    timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                VkSubmitInfo2 submitInfo{};
                submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submitInfo.commandBufferInfoCount = 1;
                submitInfo.pCommandBufferInfos = &cmdInfo;
                submitInfo.signalSemaphoreInfoCount = 1;
                submitInfo.pSignalSemaphoreInfos = &sigInfo;
                if (vkQueueSubmit2(graphicsQueue, 1, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkQueueSubmit2 failed");
                }

                dstSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                stampSignal(dstSlot, signalVal);
                if (useMsaa && msaaSlot != nullptr) {
                    msaaSlot->layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    stampSignal(*msaaSlot, signalVal);
                }
                for (std::size_t idx : leasedBuffers) {
                    releasePooledHostBuffer(idx, signalVal);
                }
                leasedBuffers.clear();
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                static_cast<void>(unsubmitted.release());
                retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::RetireImage: {
                break;
            }
        }
        // Release task handles immediately after GPU timeline stamping so slots return to
        // inPool right away and become reusable the instant timelineSemaphore >= lastSignalVal.
        task.target = {};
        task.background = {};
        task.blendLayers.clear();
    }

    if (lastSubmittedSignal > batchStartSignal) {
        inFlightBatchTimelines.push_back(lastSubmittedSignal);
        while (inFlightBatchTimelines.size() > batchQueueCapacity) {
            waitTimelineCounter(inFlightBatchTimelines.front());
            inFlightBatchTimelines.pop_front();
        }
    }
    reclaimCompleted(false);
}


} // namespace stucanvas::graphics
