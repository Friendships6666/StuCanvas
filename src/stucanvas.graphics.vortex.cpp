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

GpuImageHandle GraphicsHub::Impl::dispatchVortexScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::art::ArtStore* artPtr,
    const ArtScene3DConfig& config) {
    static const stucanvas::art::ArtStore kEmptyArt{};
    const auto& art = artPtr ? *artPtr : kEmptyArt;
    if (width == 0 || height == 0 || width > INT_MAX || height > INT_MAX) {
        throw std::runtime_error("GraphicsHub::drawScene3D(Vortex): invalid dimensions");
    }

    const SceneSettings3D& sceneSettings = config.sceneSettings;
    // Resolve convenience overrides onto the global scene settings.
    SceneIntegrator3D srcIntegrator = sceneSettings.integrator;
    if (config.rayTraceSamplesPerPixelOverride > 0U) {
        srcIntegrator.samplesPerPixel = config.rayTraceSamplesPerPixelOverride;
    }
    if (config.rayTraceMaxTotalBouncesOverride > 0U) {
        srcIntegrator.bounces.maxTotalBounces = config.rayTraceMaxTotalBouncesOverride;
    }
    SceneDenoiser3D srcDenoiser = sceneSettings.denoiser;
    if (config.rayTraceDenoiseEnabledOverride.has_value()) {
        srcDenoiser.enabled = *config.rayTraceDenoiseEnabledOverride;
    }
    if (srcDenoiser.enabled && srcDenoiser.backend == DenoiserBackend::None) {
        srcDenoiser.backend = DenoiserBackend::OptiX;
    }
    if (!srcDenoiser.enabled) {
        srcDenoiser.backend = DenoiserBackend::None;
    }

    auto scene = std::make_shared<vortex::SceneData>();
    scene->render_settings.width_pixels = width;
    scene->render_settings.height_pixels = height;
    scene->render_settings.samples_per_pixel = std::max(1U, srcIntegrator.samplesPerPixel);
    scene->render_settings.max_total_bounces = std::max(1U, srcIntegrator.bounces.maxTotalBounces);

    // Camera (aligned with Vortex SceneCamera)
    auto& cam = scene->scene_settings.camera;
    switch (config.camera.projection) {
        case CameraProjection::Orthographic: cam.projection = vortex::CameraProjection::Orthographic; break;
        case CameraProjection::Equirectangular: cam.projection = vortex::CameraProjection::Equirectangular; break;
        case CameraProjection::Fisheye: cam.projection = vortex::CameraProjection::Fisheye; break;
        case CameraProjection::Perspective:
        default: cam.projection = vortex::CameraProjection::Perspective; break;
    }
    cam.position_meters = {static_cast<float>(config.camera.eyePositionMeters.x), static_cast<float>(config.camera.eyePositionMeters.y), static_cast<float>(config.camera.eyePositionMeters.z)};
    cam.target_meters = {static_cast<float>(config.camera.targetPositionMeters.x), static_cast<float>(config.camera.targetPositionMeters.y), static_cast<float>(config.camera.targetPositionMeters.z)};
    cam.up_direction = {static_cast<float>(config.camera.upDirection.x), static_cast<float>(config.camera.upDirection.y), static_cast<float>(config.camera.upDirection.z)};
    cam.vertical_fov_degrees = static_cast<float>(config.camera.verticalFovDegrees);
    cam.orthographic_view_height_meters = std::max(1.0e-4f, static_cast<float>(config.camera.orthographicViewHeightMeters));
    cam.near_clip_meters = std::max(1e-4f, static_cast<float>(config.camera.nearClipPlaneMeters));
    cam.far_clip_meters = std::max(cam.near_clip_meters + 1.0f, static_cast<float>(config.camera.farClipPlaneMeters));
    cam.exposure_offset_ev = static_cast<float>(config.camera.exposureOffsetEv);
    cam.depth_of_field.enabled = config.camera.depthOfField.enabled;
    cam.depth_of_field.focus_distance_meters = std::max(0.0f, static_cast<float>(config.camera.depthOfField.focusDistanceMeters));
    cam.depth_of_field.aperture_f_stop = std::max(0.0f, static_cast<float>(config.camera.depthOfField.apertureFStop));
    cam.depth_of_field.aperture_blade_count = config.camera.depthOfField.apertureBladeCount;
    cam.depth_of_field.blade_rotation_radians = static_cast<float>(config.camera.depthOfField.bladeRotationRad);
    cam.lens.focal_length_mm = std::max(1.0e-3f, static_cast<float>(config.camera.lens.focalLengthMm));
    cam.lens.sensor_width_mm = std::max(1.0e-3f, static_cast<float>(config.camera.lens.sensorWidthMm));
    cam.lens.physical_fov_enabled = config.camera.lens.physicalFovEnabled;
    cam.lens.radial_distortion_k1 = static_cast<float>(config.camera.lens.radialDistortionK1);
    cam.lens.radial_distortion_k2 = static_cast<float>(config.camera.lens.radialDistortionK2);
    cam.lens.anamorphic_squeeze_ratio = static_cast<float>(config.camera.lens.anamorphicSqueezeRatio);
    cam.lens.vignetting_strength = static_cast<float>(config.camera.lens.vignettingStrength);
    cam.motion.enabled = config.camera.motion.enabled;
    cam.motion.end_position_meters = {static_cast<float>(config.camera.motion.endEyePositionMeters.x), static_cast<float>(config.camera.motion.endEyePositionMeters.y), static_cast<float>(config.camera.motion.endEyePositionMeters.z)};
    cam.motion.end_target_meters = {static_cast<float>(config.camera.motion.endTargetMeters.x), static_cast<float>(config.camera.motion.endTargetMeters.y), static_cast<float>(config.camera.motion.endTargetMeters.z)};
    cam.motion.end_up_direction = {static_cast<float>(config.camera.motion.endUpDirection.x), static_cast<float>(config.camera.motion.endUpDirection.y), static_cast<float>(config.camera.motion.endUpDirection.z)};
    cam.motion.rolling_shutter_fraction = static_cast<float>(config.camera.motion.rollingShutterFraction);

    // Integrator (aligned with Vortex SceneIntegrator)
    auto& dstInt = scene->scene_settings.integrator;
    dstInt.kind = static_cast<vortex::IntegratorKind>(srcIntegrator.kind);
    dstInt.samples_per_pixel = std::max(1U, srcIntegrator.samplesPerPixel);
    dstInt.sampling_random_seed = srcIntegrator.samplingRandomSeed;
    dstInt.animated_seed_per_frame = srcIntegrator.animatedSeedPerFrame;
    dstInt.bounces.max_total_bounces = std::max(1U, srcIntegrator.bounces.maxTotalBounces);
    dstInt.bounces.max_diffuse_bounces = srcIntegrator.bounces.maxDiffuseBounces;
    dstInt.bounces.max_glossy_bounces = srcIntegrator.bounces.maxGlossyBounces;
    dstInt.bounces.max_transmission_bounces = srcIntegrator.bounces.maxTransmissionBounces;
    dstInt.bounces.max_volume_scatter_bounces = srcIntegrator.bounces.maxVolumeScatterBounces;
    dstInt.bounces.max_transparent_bounces = srcIntegrator.bounces.maxTransparentBounces;
    dstInt.sampling.sampler = static_cast<vortex::SamplerKind>(srcIntegrator.sampling.sampler);
    dstInt.sampling.adaptive_sampling_enabled = srcIntegrator.sampling.adaptiveSamplingEnabled;
    dstInt.sampling.adaptive_relative_error_threshold = srcIntegrator.sampling.adaptiveRelativeErrorThreshold;
    dstInt.sampling.adaptive_min_samples_per_pixel = srcIntegrator.sampling.adaptiveMinSamplesPerPixel;
    dstInt.sampling.russian_roulette_start_bounce = srcIntegrator.sampling.russianRouletteStartBounce;
    dstInt.sampling.russian_roulette_min_survival_probability = srcIntegrator.sampling.russianRouletteMinSurvivalProbability;
    dstInt.clamping.direct_radiance_clamp_max = srcIntegrator.clamping.directRadianceClampMax;
    dstInt.clamping.indirect_radiance_clamp_max = srcIntegrator.clamping.indirectRadianceClampMax;
    dstInt.clamping.reflective_caustics_enabled = srcIntegrator.clamping.reflectiveCausticsEnabled;
    dstInt.clamping.refractive_caustics_enabled = srcIntegrator.clamping.refractiveCausticsEnabled;
    dstInt.clamping.subpixel_jitter_scale = srcIntegrator.clamping.subpixelJitterScale;
    dstInt.volume.step_rate_scale = srcIntegrator.volume.stepRateScale;
    dstInt.volume.max_integration_steps = std::max(32U, srcIntegrator.volume.maxIntegrationSteps);
    dstInt.volume.homogeneous_analytic_shortcut_enabled = srcIntegrator.volume.homogeneousAnalyticShortcutEnabled;
    dstInt.volume.null_scattering_biasing_factor = srcIntegrator.volume.nullScatteringBiasingFactor;
    dstInt.acceleration.enable_shader_execution_reordering = srcIntegrator.acceleration.shaderExecutionReorderingEnabled;
    dstInt.acceleration.light_tree_enabled = srcIntegrator.acceleration.lightTreeEnabled;
    dstInt.acceleration.restir_di_enabled = srcIntegrator.acceleration.restirDiEnabled;
    dstInt.acceleration.restir_gi_enabled = srcIntegrator.acceleration.restirGiEnabled;
    dstInt.acceleration.path_guiding_enabled = srcIntegrator.acceleration.pathGuidingEnabled;
    dstInt.acceleration.enable_neural_radiance_cache = srcIntegrator.acceleration.neuralRadianceCacheEnabled;
    dstInt.acceleration.mega_geometry_enabled = srcIntegrator.acceleration.megaGeometryEnabled;

    // Denoiser (aligned with Vortex SceneDenoiser)
    auto& dstDen = scene->scene_settings.denoiser;
    dstDen.enabled = srcDenoiser.enabled;
    dstDen.backend = static_cast<vortex::DenoiserBackend>(srcDenoiser.backend);
    dstDen.denoised_output_weight = srcDenoiser.denoisedOutputWeight;
    dstDen.start_denoising_after_sample = srcDenoiser.startDenoisingAfterSample;
    dstDen.keep_noisy_pass_enabled = srcDenoiser.keepNoisyPassEnabled;
    dstDen.guides.albedo_guide_enabled = srcDenoiser.guides.albedoGuideEnabled;
    dstDen.guides.normal_guide_enabled = srcDenoiser.guides.normalGuideEnabled;
    dstDen.guides.specular_albedo_guide_enabled = srcDenoiser.guides.specularAlbedoGuideEnabled;
    dstDen.guides.guide_prefilter_enabled = srcDenoiser.guides.guidePrefilterEnabled;
    dstDen.temporal.enabled = srcDenoiser.temporal.enabled;
    dstDen.temporal.motion_vectors_enabled = srcDenoiser.temporal.motionVectorsEnabled;
    dstDen.temporal.flow_trustworthiness_enabled = srcDenoiser.temporal.flowTrustworthinessEnabled;
    dstDen.temporal.previous_output_enabled = srcDenoiser.temporal.previousOutputEnabled;
    dstDen.temporal.history_blend_weight = srcDenoiser.temporal.historyBlendWeight;
    dstDen.optix.model_kind = static_cast<vortex::OptixModelKind>(srcDenoiser.optix.modelKind);
    dstDen.optix.alpha_mode = static_cast<vortex::OptixAlphaMode>(srcDenoiser.optix.alphaMode);
    dstDen.optix.denoise_aov_layers_enabled = srcDenoiser.optix.denoiseAovLayersEnabled;
    dstDen.optix.upscale_2x_enabled = srcDenoiser.optix.upscale2xEnabled;
    dstDen.oidn.quality = static_cast<vortex::OidnQuality>(srcDenoiser.oidn.quality);
    dstDen.oidn.hdr_input_enabled = srcDenoiser.oidn.hdrInputEnabled;
    dstDen.oidn.clean_auxiliary_images = srcDenoiser.oidn.cleanAuxiliaryImages;
    dstDen.oidn.input_radiance_scale = srcDenoiser.oidn.inputRadianceScale;

    // DLSS (aligned with Vortex SceneDlss)
    const SceneDlss3D& srcDlss = sceneSettings.dlss;
    auto& dstDlss = scene->scene_settings.dlss;
    dstDlss.enabled = srcDlss.enabled;
    dstDlss.mode = static_cast<vortex::DlssMode>(srcDlss.mode);
    dstDlss.quality = static_cast<vortex::DlssQuality>(srcDlss.quality);
    dstDlss.temporal.custom_render_scale_factor = srcDlss.temporal.customRenderScaleFactor;
    dstDlss.temporal.subpixel_jitter_enabled = srcDlss.temporal.subpixelJitterEnabled;
    dstDlss.temporal.motion_vector_scale_xy = {srcDlss.temporal.motionVectorScaleXy[0], srcDlss.temporal.motionVectorScaleXy[1]};
    dstDlss.temporal.depth_inverted_enabled = srcDlss.temporal.depthInvertedEnabled;
    dstDlss.temporal.jittered_motion_vectors_enabled = srcDlss.temporal.jitteredMotionVectorsEnabled;
    dstDlss.ray_recon_guides.output_diffuse_albedo_enabled = srcDlss.rayReconGuides.outputDiffuseAlbedoEnabled;
    dstDlss.ray_recon_guides.output_specular_albedo_enabled = srcDlss.rayReconGuides.outputSpecularAlbedoEnabled;
    dstDlss.ray_recon_guides.output_normals_roughness_enabled = srcDlss.rayReconGuides.outputNormalsRoughnessEnabled;
    dstDlss.ray_recon_guides.output_specular_hit_dist_enabled = srcDlss.rayReconGuides.outputSpecularHitDistEnabled;
    dstDlss.ray_recon_guides.output_motion_vectors_enabled = srcDlss.rayReconGuides.outputMotionVectorsEnabled;
    dstDlss.controls.model_preset = static_cast<vortex::DlssPreset>(srcDlss.controls.modelPreset);
    dstDlss.controls.auto_exposure_enabled = srcDlss.controls.autoExposureEnabled;
    dstDlss.controls.pre_exposure_scale = srcDlss.controls.preExposureScale;
    dstDlss.controls.require_vulkan_interop_enabled = srcDlss.controls.requireVulkanInteropEnabled;
    dstDlss.controls.show_debug_watermark_enabled = srcDlss.controls.showDebugWatermarkEnabled;
    dstDlss.neural_rendering.neural_rendering_strength = srcDlss.neuralRendering.neuralRenderingStrength;
    dstDlss.neural_rendering.lock_geometry_edges_enabled = srcDlss.neuralRendering.lockGeometryEdgesEnabled;
    dstDlss.neural_rendering.feed_material_buffers_enabled = srcDlss.neuralRendering.feedMaterialBuffersEnabled;
    dstDlss.neural_rendering.temporal_consistency_enabled = srcDlss.neuralRendering.temporalConsistencyEnabled;
    dstDlss.neural_rendering.precision = static_cast<vortex::NeuralPrecision>(srcDlss.neuralRendering.precision);
    dstDlss.frame_gen.mode = static_cast<vortex::MultiFrameGenMode>(srcDlss.frameGen.mode);
    dstDlss.frame_gen.target_frames_per_second = srcDlss.frameGen.targetFramesPerSecond;
    dstDlss.frame_gen.frame_sub_index = srcDlss.frameGen.frameSubIndex;
    dstDlss.frame_gen.optical_flow_enabled = srcDlss.frameGen.opticalFlowEnabled;
    dstDlss.frame_gen.reflex_mode = static_cast<vortex::ReflexMode>(srcDlss.frameGen.reflexMode);
    dstDlss.guided_neural_3d.style = static_cast<vortex::Dlss5StylePreset>(srcDlss.guidedNeural3d.style);
    dstDlss.guided_neural_3d.structure_intensity = srcDlss.guidedNeural3d.structureIntensity;
    dstDlss.guided_neural_3d.tone_intensity = srcDlss.guidedNeural3d.toneIntensity;
    dstDlss.guided_neural_3d.skin_intensity = srcDlss.guidedNeural3d.skinIntensity;
    dstDlss.guided_neural_3d.automask_weight = srcDlss.guidedNeural3d.automaskWeight;
    dstDlss.guided_neural_3d.noise_injection_strength = srcDlss.guidedNeural3d.noiseInjectionStrength;
    dstDlss.guided_neural_3d.artistic_intent_lock = srcDlss.guidedNeural3d.artisticIntentLock;
    dstDlss.guided_neural_3d.contact_shadow_boost = srcDlss.guidedNeural3d.contactShadowBoost;
    dstDlss.guided_neural_3d.micro_detail_synthesis = srcDlss.guidedNeural3d.microDetailSynthesis;
    dstDlss.guided_neural_3d.enable_semantic_ai_mask = srcDlss.guidedNeural3d.enableSemanticAiMask;
    dstDlss.guided_neural_3d.use_object_id_semantics = srcDlss.guidedNeural3d.useObjectIdSemantics;
    dstDlss.guided_neural_3d.semantic_preservation = srcDlss.guidedNeural3d.semanticPreservation;
    dstDlss.guided_neural_3d.bypass_object_ids = srcDlss.guidedNeural3d.bypassObjectIds;

    // AI generation (aligned with Vortex SceneAiGen)
    const SceneAiGen3D& srcAiGen = sceneSettings.aiGen;
    auto& dstAiGen = scene->scene_settings.ai_gen;
    dstAiGen.enabled = srcAiGen.enabled;
    dstAiGen.mode = static_cast<vortex::AiGenMode>(srcAiGen.mode);
    dstAiGen.denoise_strength_01 = srcAiGen.denoiseStrength01;
    dstAiGen.classifier_free_guidance_scale = srcAiGen.classifierFreeGuidanceScale;
    dstAiGen.depth_control_weight = srcAiGen.depthControlWeight;
    dstAiGen.normal_control_weight = srcAiGen.normalControlWeight;
    dstAiGen.albedo_control_weight = srcAiGen.albedoControlWeight;
    dstAiGen.style_tint_linear_rgb = {srcAiGen.styleTintLinearRgb[0], srcAiGen.styleTintLinearRgb[1], srcAiGen.styleTintLinearRgb[2]};
    dstAiGen.style_contrast = srcAiGen.styleContrast;
    dstAiGen.random_seed = srcAiGen.randomSeed;
    dstAiGen.temporal_coherence_enabled = srcAiGen.temporalCoherenceEnabled;

    // Anti-aliasing
    const auto& srcAa = sceneSettings.antiAliasing;
    auto& dstAa = scene->anti_aliasing;
    dstAa.mode = static_cast<vortex::AntiAliasingMode>(srcAa.mode);
    dstAa.pixel_filter_kind = static_cast<vortex::PixelFilterKind>(srcAa.pixelFilterKind);
    dstAa.filter_width_pixels = std::max(0.25f, srcAa.filterWidthPixels);
    dstAa.blue_noise_enabled = srcAa.blueNoiseEnabled;
    dstAa.ray_cones_enabled = srcAa.rayConesEnabled;
    dstAa.mip_bias = srcAa.mipBias;
    dstAa.roughness_antialiasing_enabled = srcAa.roughnessAntialiasingEnabled;

    // Photographic post-processing (Vortex native CUDA HDR pipeline)
    const auto& srcPp = sceneSettings.postProcess;
    auto& dstPp = scene->scene_settings.post_process;
    dstPp.enabled = srcPp.enabled;
    dstPp.exposure_ev = srcPp.exposureEv;
    dstPp.tonemap_operator = static_cast<std::uint8_t>(srcPp.tonemap);
    dstPp.bloom_intensity = std::max(0.0f, srcPp.bloomIntensity);
    dstPp.bloom_threshold = std::max(0.0f, srcPp.bloomThreshold);
    dstPp.bloom_radius_px = std::clamp(srcPp.bloomRadiusPx, 1.0f, 128.0f);
    dstPp.glare_intensity = std::max(0.0f, srcPp.glareIntensity);
    dstPp.glare_threshold = std::max(0.0f, srcPp.glareThreshold);
    dstPp.vignette_strength = std::max(0.0f, srcPp.vignetteStrength);
    dstPp.chromatic_aberration = std::max(0.0f, srcPp.chromaticAberration);
    dstPp.film_grain_strength = std::max(0.0f, srcPp.filmGrainStrength);
    dstPp.film_grain_seed = srcPp.filmGrainSeed;
    dstPp.contrast = std::max(0.0f, srcPp.contrast);
    dstPp.saturation = std::max(0.0f, srcPp.saturation);
    dstPp.temperature = std::clamp(srcPp.temperature, -1.0f, 1.0f);
    dstPp.tint = std::clamp(srcPp.tint, -1.0f, 1.0f);

    // Environment
    const auto& srcEnv = sceneSettings.environment;
    auto& dstEnv = scene->scene_settings.environment;
    dstEnv.kind = static_cast<vortex::EnvironmentKind>(srcEnv.kind);
    dstEnv.background_zenith_color_linear_rgb = {srcEnv.zenithColorLinearRgb[0], srcEnv.zenithColorLinearRgb[1], srcEnv.zenithColorLinearRgb[2]};
    dstEnv.horizon_color_linear_rgb = {srcEnv.horizonColorLinearRgb[0], srcEnv.horizonColorLinearRgb[1], srcEnv.horizonColorLinearRgb[2]};
    dstEnv.ground_color_linear_rgb = {srcEnv.groundColorLinearRgb[0], srcEnv.groundColorLinearRgb[1], srcEnv.groundColorLinearRgb[2]};
    dstEnv.tint_linear_rgb = {srcEnv.tintLinearRgb[0], srcEnv.tintLinearRgb[1], srcEnv.tintLinearRgb[2]};
    dstEnv.intensity_scale = std::max(0.0f, srcEnv.environmentIntensityScale);
    // StuCanvas stores radians; Vortex lowering expects degrees for rotation_yaw.
    dstEnv.rotation_yaw_degrees = srcEnv.environmentRotationYawRad * (180.0f / 3.14159265358979323846f);
    dstEnv.hdri.uv_offset = {srcEnv.hdriUvOffsetU, srcEnv.hdriUvOffsetV};
    dstEnv.hdri.mis_enabled = srcEnv.hdriMisEnabled;
    dstEnv.hdri.max_luminance_clamp = std::max(0.0f, srcEnv.hdriMaxLuminanceClamp);
    dstEnv.physical_sky.sun_elevation_degrees = srcEnv.sunElevationDeg;
    dstEnv.physical_sky.sun_azimuth_degrees = srcEnv.sunAzimuthDeg;
    dstEnv.physical_sky.sun_angular_radius_degrees = std::clamp(srcEnv.sunAngularRadiusDeg, 0.0f, 45.0f);
    dstEnv.physical_sky.sun_radiance_scale = srcEnv.physicalSunRadianceScale;
    dstEnv.physical_sky.turbidity_factor = srcEnv.skyTurbidityFactor;
    dstEnv.physical_sky.ozone_absorption_factor = srcEnv.skyOzoneAbsorptionFactor;
    dstEnv.physical_sky.ground_albedo_linear_rgb = {srcEnv.skyGroundAlbedoLinearRgb[0], srcEnv.skyGroundAlbedoLinearRgb[1], srcEnv.skyGroundAlbedoLinearRgb[2]};
    dstEnv.atmosphere.enabled = srcEnv.analyticAtmosphereEnabled;
    dstEnv.atmosphere.scatter_color_linear_rgb = {srcEnv.analyticAtmosphereScatterColorLinearRgb[0], srcEnv.analyticAtmosphereScatterColorLinearRgb[1], srcEnv.analyticAtmosphereScatterColorLinearRgb[2]};
    dstEnv.atmosphere.absorption_color_linear_rgb = {srcEnv.analyticAtmosphereAbsorptionColorLinearRgb[0], srcEnv.analyticAtmosphereAbsorptionColorLinearRgb[1], srcEnv.analyticAtmosphereAbsorptionColorLinearRgb[2]};
    dstEnv.atmosphere.density_per_meter = std::max(0.0f, srcEnv.analyticAtmosphereDensityPerMeter);
    dstEnv.atmosphere.henyey_greenstein_g = std::clamp(srcEnv.analyticAtmosphereHenyeyGreensteinG, -0.99f, 0.99f);
    dstEnv.atmosphere.height_falloff_per_meter = std::max(0.0f, srcEnv.analyticAtmosphereHeightFalloffPerMeter);
    dstEnv.atmosphere.base_height_meters = srcEnv.analyticAtmosphereBaseHeightMeters;
    dstEnv.visibility.visible_to_camera = srcEnv.visibleToCamera;
    dstEnv.visibility.visible_to_glossy = srcEnv.visibleToGlossy;
    dstEnv.visibility.visible_to_diffuse = srcEnv.visibleToDiffuse;
    dstEnv.visibility.override_camera_background_enabled = srcEnv.overrideCameraBackgroundEnabled;
    dstEnv.visibility.camera_background_color_linear_rgb = {srcEnv.cameraBackgroundColorLinearRgb[0], srcEnv.cameraBackgroundColorLinearRgb[1], srcEnv.cameraBackgroundColorLinearRgb[2]};

    // Texture resolver
    std::unordered_map<std::uint32_t, vortex::Id> texIdMap;
    auto resolveTex = [&](std::uint32_t srcTexId) -> vortex::Id {
        if (srcTexId == 0U) return 0U;
        if (auto it = texIdMap.find(srcTexId); it != texIdMap.end()) return it->second;
        const auto* t = art.findTexture(srcTexId);
        if (!t) return 0U;
        vortex::TextureAsset vt{};
        vt.id = static_cast<vortex::Id>(scene->resource_pool.textures.size() + 1U);
        vt.width = t->width;
        vt.height = t->height;
        vt.format = (t->format == stucanvas::art::TextureFormat::Float32Rgba)
            ? vortex::PixelFormat::RGBA32F
            : vortex::PixelFormat::RGBA8_UNorm;
        vt.color_space = (t->format == stucanvas::art::TextureFormat::Rgba8Srgb)
            ? vortex::ColorSpace::SRGB
            : vortex::ColorSpace::Linear;
        auto toWrap = [](stucanvas::art::TextureWrap w) {
            switch (w) {
                case stucanvas::art::TextureWrap::ClampToEdge: return vortex::WrapMode::Clamp;
                case stucanvas::art::TextureWrap::MirroredRepeat: return vortex::WrapMode::Mirror;
                case stucanvas::art::TextureWrap::Repeat:
                default: return vortex::WrapMode::Repeat;
            }
        };
        vt.wrap_u = toWrap(t->wrapU);
        vt.wrap_v = toWrap(t->wrapV);
        // Vortex exposes a single filter; nearest wins if either StuCanvas filter requests it.
        vt.filter = (t->minFilter == stucanvas::art::TextureFilter::Nearest ||
                     t->magFilter == stucanvas::art::TextureFilter::Nearest)
            ? vortex::FilterMode::Nearest
            : vortex::FilterMode::Linear;
        if (t->format == stucanvas::art::TextureFormat::Float32Rgba) {
            const auto* b = reinterpret_cast<const std::byte*>(t->floatPixels.data());
            vt.pixels.assign(b, b + t->floatPixels.size() * sizeof(float));
        } else {
            const auto* b = reinterpret_cast<const std::byte*>(t->rgbaBytes.data());
            vt.pixels.assign(b, b + t->rgbaBytes.size());
        }
        scene->resource_pool.textures.push_back(std::move(vt));
        texIdMap[srcTexId] = scene->resource_pool.textures.back().id;
        return scene->resource_pool.textures.back().id;
    };

    if (srcEnv.hdriTextureId != 0U) {
        dstEnv.hdri.texture_id = resolveTex(srcEnv.hdriTextureId);
    }
    if (sceneSettings.dlss.guidedNeural3d.engineMaskTextureId != 0U) {
        scene->scene_settings.dlss.guided_neural_3d.engine_mask_texture_id =
            resolveTex(sceneSettings.dlss.guidedNeural3d.engineMaskTextureId);
    }

    auto hasTexture = [&](const std::uint32_t texId) {
        return texId != 0U && art.findTexture(texId) != nullptr;
    };
    auto makeTexBinding = [&](const std::uint32_t texId,
                              const std::uint8_t channel,
                              const std::uint8_t uvSet,
                              const std::array<float, 4>& factor,
                              const float uvScaleX,
                              const float uvScaleY,
                              const float uvOffsetX,
                              const float uvOffsetY,
                              const float uvRotationRad) {
        vortex::TextureBinding tb{};
        tb.texture_id = resolveTex(texId);
        tb.channel = channel;
        tb.uv_set = uvSet;
        tb.uv_scale = {uvScaleX, uvScaleY};
        tb.uv_offset = {uvOffsetX, uvOffsetY};
        tb.uv_rotation = uvRotationRad;
        tb.factor = {factor[0], factor[1], factor[2], factor[3]};
        return tb;
    };
    const auto bindOpenPbrTex = [&](const std::uint32_t texId,
                                    const std::uint8_t channel,
                                    const std::array<float, 4>& factor,
                                    const stucanvas::art::OpenPbrMaterialNode& om) {
        return makeTexBinding(texId, channel, om.uvSet, factor,
                              om.uvScaleX, om.uvScaleY, om.uvOffsetX, om.uvOffsetY, om.uvRotationRad);
    };
    const auto scalarFactor = [](const float v) {
        return std::array<float, 4>{v, v, v, 1.0f};
    };
    const auto colorFactor = [](const std::array<float, 3>& c) {
        return std::array<float, 4>{c[0], c[1], c[2], 1.0f};
    };
    // ArtProfile resolver. Surface materials share one profile per art id;
    // volume profiles are keyed by (art id, density resource, temperature resource)
    // so the same VolumeMaterial can be reused by multiple Volume3d resources.
    std::unordered_map<std::uint32_t, vortex::Id> artProfileMap;
    std::map<std::array<std::uint32_t, 4>, vortex::Id> volumeProfileMap;
    auto resolveArtProfile = [&](std::uint32_t artId,
                                 vortex::Id volumeResId = 0,
                                 vortex::Id tempResId = 0,
                                 vortex::Id emissionResId = 0,
                                 const stucanvas::art::OpenPbrMaterialNode* inlineOm = nullptr,
                                 const stucanvas::art::AnimeMaterialNode* inlineAm = nullptr,
                                 const stucanvas::art::VolumeMaterialNode* inlineVm = nullptr) -> vortex::Id {
        if (const auto* vm = (inlineVm != nullptr) ? inlineVm : art.findVolumeMaterial(artId)) {
            const std::array<std::uint32_t, 4> key{
                artId, static_cast<std::uint32_t>(volumeResId), static_cast<std::uint32_t>(tempResId),
                static_cast<std::uint32_t>(emissionResId)};
            if (inlineVm == nullptr) {
                if (auto it = volumeProfileMap.find(key); it != volumeProfileMap.end()) return it->second;
            }
            const vortex::Id profileId = static_cast<vortex::Id>(scene->art_pool.profiles.size() + 1U);
            vortex::ArtProfile prof{};
            prof.id = profileId;
            vortex::VolumeArtAsset va{};
            va.id = static_cast<vortex::Id>(scene->art_pool.volumes.size() + 1U);
            va.kind = (vm->kind == stucanvas::art::VolumeKind::Homogeneous)
                ? vortex::VolumeKind::Homogeneous
                : vortex::VolumeKind::Heterogeneous;
            va.volume_resource_id = volumeResId;
            va.temperature_field_resource_id = tempResId;
            va.emission_field_resource_id = emissionResId;
            va.scatter_color_linear_rgb = {vm->scatteringColorLinearRgb[0], vm->scatteringColorLinearRgb[1], vm->scatteringColorLinearRgb[2]};
            va.absorption_color_linear_rgb = {vm->absorptionColorLinearRgb[0], vm->absorptionColorLinearRgb[1], vm->absorptionColorLinearRgb[2]};
            va.density_per_meter = vm->densityPerMeter;
            va.henyey_greenstein_g = vm->henyeyGreensteinG;
            va.rayleigh_phase_mix_weight = vm->rayleighPhaseMixWeight;
            va.emission_intensity_scale = vm->emissionIntensityScale;
            va.blackbody_emission_scale = vm->blackbodyEmissionScale;
            va.emission_color_linear_rgb = {vm->emissionColorLinearRgb[0], vm->emissionColorLinearRgb[1], vm->emissionColorLinearRgb[2]};
            va.blackbody_temperature_enabled = vm->blackbodyTemperatureEnabled;
            va.temperature_scale_kelvin = vm->temperatureScaleKelvin;
            va.temperature_offset_kelvin = vm->temperatureOffsetKelvin;
            va.noise_strength_01 = vm->noiseStrength01;
            va.noise_frequency_per_meter = vm->noiseFrequencyPerMeter;
            va.noise_octaves = vm->noiseOctaves;
            va.height_falloff_per_meter = vm->heightFalloffPerMeter;
            va.base_height_meters = vm->baseHeightMeters;
            va.multi_scatter_boost_factor = vm->multiScatterBoostFactor;
            scene->art_pool.volumes.push_back(std::move(va));
            prof.volume_id = scene->art_pool.volumes.back().id;
            scene->art_pool.profiles.push_back(std::move(prof));
            if (inlineVm == nullptr) {
                volumeProfileMap[key] = profileId;
            }
            return profileId;
        }
        const bool hasInlineSurface = (inlineOm != nullptr || inlineAm != nullptr);
        if (!hasInlineSurface) {
            if (auto it = artProfileMap.find(artId); it != artProfileMap.end()) return it->second;
        }
        const vortex::Id profileId = static_cast<vortex::Id>(scene->art_pool.profiles.size() + 1U);
        vortex::ArtProfile prof{};
        prof.id = profileId;

        if (const auto* om = (inlineOm != nullptr) ? inlineOm : art.findOpenPbrMaterial(artId)) {
            vortex::OpenPbrShader s{};
            const auto bindFloat = [&](const std::uint32_t texId, const float scalar, const std::uint8_t channel,
                                       const std::array<float, 4>& factor) -> vortex::FloatParam {
                return hasTexture(texId)
                    ? vortex::FloatParam{bindOpenPbrTex(texId, channel, factor, *om)}
                    : vortex::FloatParam{scalar};
            };
            const auto bindVec3 = [&](const std::uint32_t texId, const std::array<float, 3>& color,
                                      const std::uint8_t channel) -> vortex::Vec3Param {
                return hasTexture(texId)
                    ? vortex::Vec3Param{bindOpenPbrTex(texId, channel, colorFactor(color), *om)}
                    : vortex::Vec3Param{vortex::Vec3{color[0], color[1], color[2]}};
            };
            s.base_weight = bindFloat(om->baseWeightMapId, om->baseWeight, 0, scalarFactor(om->baseWeight));
            if (hasTexture(om->baseColorMapId)) {
                s.base_color = bindOpenPbrTex(om->baseColorMapId, 0,
                    {om->baseColor[0], om->baseColor[1], om->baseColor[2], om->baseColor[3]}, *om);
            } else {
                s.base_color = vortex::Vec3{om->baseColor[0], om->baseColor[1], om->baseColor[2]};
            }
            s.base_diffuse_roughness = om->diffuseRoughness;
            s.base_metalness = bindFloat(om->metallicMapId, om->metallic, om->metallicMapChannel,
                                         scalarFactor(om->metallic));
            s.specular_weight = bindFloat(om->specularWeightMapId, om->specularWeight, 0,
                                          scalarFactor(om->specularWeight));
            s.specular_color = bindVec3(om->specularColorMapId, om->specularColor, 0);
            s.specular_roughness = bindFloat(om->roughnessMapId, om->roughness, om->roughnessMapChannel,
                                             scalarFactor(om->roughness));
            s.specular_roughness_anisotropy = om->anisotropy;
            s.specular_anisotropy_rotation = om->anisotropyRotation;
            s.specular_ior = om->ior;
            if (hasTexture(om->specularAnisotropyMapId)) {
                s.specular_anisotropy_map = bindOpenPbrTex(
                    om->specularAnisotropyMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }
            s.coat_weight = bindFloat(om->coatWeightMapId, om->coatWeight, 0, scalarFactor(om->coatWeight));
            s.coat_color = vortex::Vec3{om->coatColor[0], om->coatColor[1], om->coatColor[2]};
            s.coat_roughness = bindFloat(om->coatRoughnessMapId, om->coatRoughness, 0,
                                         scalarFactor(om->coatRoughness));
            s.coat_roughness_anisotropy = om->coatRoughnessAnisotropy;
            s.coat_ior = om->coatIor;
            s.coat_darkening = om->coatDarkening;
            s.coat_anisotropy_rotation = om->coatAnisotropyRotation;
            s.fuzz_weight = bindFloat(om->fuzzWeightMapId, om->fuzzWeight, 0, scalarFactor(om->fuzzWeight));
            s.fuzz_color = bindVec3(om->fuzzColorMapId, om->fuzzColor, 0);
            s.fuzz_roughness = bindFloat(om->fuzzRoughnessMapId, om->fuzzRoughness, 0,
                                         scalarFactor(om->fuzzRoughness));
            s.subsurface_weight = om->subsurfaceWeight;
            s.subsurface_color = vortex::Vec3{om->subsurfaceColor[0], om->subsurfaceColor[1], om->subsurfaceColor[2]};
            s.subsurface_radius = om->subsurfaceRadius;
            s.subsurface_radius_scale = vortex::Vec3{om->subsurfaceRadiusScale[0], om->subsurfaceRadiusScale[1], om->subsurfaceRadiusScale[2]};
            s.subsurface_scatter_anisotropy = om->subsurfaceAnisotropy;
            s.transmission_weight = bindFloat(om->transmissionMapId, om->transmissionWeight, 0,
                                              scalarFactor(om->transmissionWeight));
            s.transmission_color = bindVec3(om->transmissionColorMapId, om->transmissionColor, 0);
            s.transmission_depth = om->transmissionDepth;
            s.transmission_scatter = vortex::Vec3{om->transmissionScatter[0], om->transmissionScatter[1], om->transmissionScatter[2]};
            s.transmission_scatter_anisotropy = om->transmissionAnisotropy;
            s.transmission_dispersion_scale = om->dispersionScale;
            s.transmission_dispersion_abbe_number = om->dispersionAbbeNumber;
            s.thin_film_weight = bindFloat(om->thinFilmWeightMapId, om->thinFilmWeight, 0,
                                           scalarFactor(om->thinFilmWeight));
            s.thin_film_thickness = om->thinFilmThicknessNm * 0.001f;
            s.thin_film_thickness_min = std::max(0.0f, om->thinFilmThicknessMinNm * 0.001f);
            s.thin_film_ior = om->thinFilmIor;
            if (hasTexture(om->thinFilmThicknessMapId)) {
                s.thin_film_thickness = bindOpenPbrTex(
                    om->thinFilmThicknessMapId, 0, {0.001f, 0.001f, 0.001f, 1.0f}, *om);
            }
            s.emission_luminance = om->emissionLuminance;
            s.emission_color = bindVec3(om->emissiveMapId, om->emissionColor, 0);
            s.geometry_opacity = om->opacity;
            s.geometry_thin_walled = om->thinWalled;
            s.normal_scale = om->normalScale;
            s.coat_normal_scale = om->coatNormalScale;
            s.occlusion_strength = std::clamp(om->occlusionStrength, 0.0f, 1.0f);
            s.alpha_mode = om->alphaBlend ? vortex::AlphaMode::Blend
                : (om->alphaMask ? vortex::AlphaMode::Mask : vortex::AlphaMode::Opaque);
            s.alpha_cutoff = std::clamp(om->alphaCutoff, 0.0f, 1.0f);
            s.double_sided = om->doubleSided;
            s.unlit = om->unlit;
            s.diffuse_transmission_weight = bindFloat(
                om->diffuseTransmissionWeightMapId, om->diffuseTransmissionWeight, 0,
                scalarFactor(om->diffuseTransmissionWeight));
            s.diffuse_transmission_color = bindVec3(
                om->diffuseTransmissionColorMapId, om->diffuseTransmissionColor, 0);
            if (hasTexture(om->normalMapId)) {
                s.normal_map = bindOpenPbrTex(om->normalMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }
            if (hasTexture(om->coatNormalMapId)) {
                s.coat_normal_map = bindOpenPbrTex(om->coatNormalMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }
            if (hasTexture(om->occlusionMapId)) {
                s.occlusion_map = bindOpenPbrTex(om->occlusionMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }

            const vortex::Id surfId = static_cast<vortex::Id>(scene->art_pool.surfaces.size() + 1U);
            scene->art_pool.surfaces.push_back(vortex::SurfaceShaderAsset{.id = surfId, .surface = std::move(s)});
            prof.surface_id = surfId;
        } else if (const auto* am = (inlineAm != nullptr) ? inlineAm : art.findAnimeMaterial(artId)) {
            vortex::AnimeShader s{};
            const auto bindAnimeTex = [&](const std::uint32_t texId, const std::uint8_t channel,
                                          const std::array<float, 4>& factor) {
                return makeTexBinding(texId, channel, am->uvSet, factor,
                                      am->uvScaleX, am->uvScaleY, am->uvOffsetX, am->uvOffsetY, am->uvRotationRad);
            };
            const auto bindAnimeFloat = [&](const std::uint32_t texId, const float scalar,
                                            const std::array<float, 4>& factor) -> vortex::FloatParam {
                return hasTexture(texId) ? vortex::FloatParam{bindAnimeTex(texId, 0, factor)}
                                         : vortex::FloatParam{scalar};
            };
            const auto bindAnimeVec3 = [&](const std::uint32_t texId, const std::array<float, 3>& color) -> vortex::Vec3Param {
                return hasTexture(texId) ? vortex::Vec3Param{bindAnimeTex(texId, 0, colorFactor(color))}
                                         : vortex::Vec3Param{vortex::Vec3{color[0], color[1], color[2]}};
            };
            s.base_color = bindAnimeVec3(am->baseColorMapId, am->baseColor);
            s.shadow_color = bindAnimeVec3(am->shadowColorMapId, am->shadowColor);
            s.deep_shadow_color = bindAnimeVec3(am->deepShadowColorMapId, am->deepShadowColor);
            s.threshold = bindAnimeFloat(am->thresholdMapId, am->threshold, scalarFactor(am->threshold));
            s.opacity = bindAnimeFloat(am->opacityMapId, am->opacity, scalarFactor(am->opacity));
            s.shadow_softness = am->shadowSoftness;
            s.deep_shadow_threshold = am->deepShadowThreshold;
            if (hasTexture(am->rampTextureId)) s.ramp_texture = bindAnimeTex(am->rampTextureId, 0, {1, 1, 1, 1});
            if (hasTexture(am->sdfFaceShadowMapId)) s.sdf_face_shadow_map = bindAnimeTex(am->sdfFaceShadowMapId, 0, {1, 1, 1, 1});
            s.sss_color = {am->sssColor[0], am->sssColor[1], am->sssColor[2]};
            s.sss_width = am->sssWidth;
            s.sss_intensity = am->sssIntensity;
            s.metalness = bindAnimeFloat(am->metalnessMapId, am->metalness, scalarFactor(am->metalness));
            s.roughness = bindAnimeFloat(am->roughnessMapId, am->roughness, scalarFactor(am->roughness));
            s.specular_color = {am->specularColor[0], am->specularColor[1], am->specularColor[2]};
            s.specular_intensity = am->specularIntensity;
            s.specular_size = am->specularSize;
            s.specular_softness = am->specularSoftness;
            s.enable_hair_angel_ring = am->enableHairAngelRing;
            s.hair_ring_shift = am->hairRingShift;
            s.hair_ring_width = am->hairRingWidth;
            s.rim_color = {am->rimColor[0], am->rimColor[1], am->rimColor[2]};
            s.rim_intensity = am->rimIntensity;
            s.rim_power = am->rimPower;
            s.rim_threshold = am->rimThreshold;
            s.rim_softness = am->rimSoftness;
            s.rim_light_mask = am->rimLightMask;
            s.outline_color = {am->outlineColor[0], am->outlineColor[1], am->outlineColor[2]};
            s.outline_width = am->outlineWidth;
            s.emission_color = bindAnimeVec3(am->emissionColorMapId, am->emissionColor);
            s.emission_intensity = am->emissionIntensity;
            if (hasTexture(am->matcapTextureId)) s.matcap_texture = bindAnimeTex(am->matcapTextureId, 0, {1, 1, 1, 1});
            s.matcap_intensity = am->matcapIntensity;
            s.gi_receive_strength = am->giReceiveStrength;
            s.alpha_mode = am->alphaMask ? vortex::AlphaMode::Mask : vortex::AlphaMode::Opaque;
            s.alpha_cutoff = std::clamp(am->alphaCutoff, 0.0f, 1.0f);
            s.double_sided = am->doubleSided;
            if (hasTexture(am->normalMapId)) s.normal_map = bindAnimeTex(am->normalMapId, 0, {1, 1, 1, 1});

            const vortex::Id surfId = static_cast<vortex::Id>(scene->art_pool.surfaces.size() + 1U);
            scene->art_pool.surfaces.push_back(vortex::SurfaceShaderAsset{.id = surfId, .surface = std::move(s)});
            prof.surface_id = surfId;
        } else {
            const vortex::Id surfId = static_cast<vortex::Id>(scene->art_pool.surfaces.size() + 1U);
            scene->art_pool.surfaces.push_back(vortex::SurfaceShaderAsset{.id = surfId, .surface = vortex::OpenPbrShader{}});
            prof.surface_id = surfId;
        }

        scene->art_pool.profiles.push_back(std::move(prof));
        if (!hasInlineSurface) {
            artProfileMap[artId] = profileId;
        }
        return profileId;
    };

    // Begin automatic content-addressed cache epoch (stateless user API, zero redundant CPU/GPU work)
    ++vortexCacheEpoch;
    std::unordered_set<vortex::Id> frameMeshIds;
    std::unordered_set<vortex::Id> frameVolumeIds;

    auto hashMeshContent = [](const stucanvas::modeling::Mesh3d& mesh,
                              const std::vector<float>& customUvs,
                              const std::vector<float>& customNormals,
                              const std::vector<float>& vcols) -> std::uint64_t {
        stucanvas::reflect::ReflectHasher h;
        h.add(mesh.pendingTransform());
        h.add(mesh.rawPositions());
        h.add(mesh.indices());
        h.add(customUvs);
        h.add(customNormals);
        h.add(vcols);
        return h.finish64();
    };

    // Build crease-angle (42 deg) smoothed vertex normals so curved pipes/cylinders shade smoothly
    // while mechanical 90-deg edges stay crisp. Runs once per unique mesh content hash.
    auto buildAutoCreaseNormals = [](vortex::MeshAsset& vm) {
        const std::size_t triCount = vm.indices.size() / 3U;
        if (triCount == 0U || vm.positions.empty()) return;

        // Weld geometrically coincident vertices (e.g. across UV seams from autoUv()) when gathering
        // incident faces so smooth shading never breaks across UV seams while still respecting sharp creases.
        struct PosKey {
            std::int64_t x, y, z;
            bool operator==(const PosKey&) const = default;
        };
        struct PosKeyHash {
            std::size_t operator()(const PosKey& k) const noexcept {
                std::size_t h = std::hash<std::int64_t>{}(k.x);
                h ^= std::hash<std::int64_t>{}(k.y) + 0x9e3779b97f4a7c15ULL + (h << 6U) + (h >> 2U);
                h ^= std::hash<std::int64_t>{}(k.z) + 0x9e3779b97f4a7c15ULL + (h << 6U) + (h >> 2U);
                return h;
            }
        };
        std::unordered_map<PosKey, std::uint32_t, PosKeyHash> posToGroup;
        posToGroup.reserve(vm.positions.size());
        std::vector<std::uint32_t> vertPosGroup(vm.positions.size());
        for (std::size_t vi = 0; vi < vm.positions.size(); ++vi) {
            const auto& p = vm.positions[vi];
            const PosKey key{
                static_cast<std::int64_t>(std::llround(static_cast<double>(p.x) * 1.0e5)),
                static_cast<std::int64_t>(std::llround(static_cast<double>(p.y) * 1.0e5)),
                static_cast<std::int64_t>(std::llround(static_cast<double>(p.z) * 1.0e5)),
            };
            auto [it, inserted] = posToGroup.emplace(key, static_cast<std::uint32_t>(posToGroup.size()));
            vertPosGroup[vi] = it->second;
        }

        std::vector<vortex::Vec3> faceNormals(triCount);
        std::vector<float> faceAreas(triCount);
        std::vector<std::vector<std::uint32_t>> posFaces(posToGroup.size());
        for (std::size_t t = 0; t < triCount; ++t) {
            const std::uint32_t i0 = vm.indices[t * 3U + 0U];
            const std::uint32_t i1 = vm.indices[t * 3U + 1U];
            const std::uint32_t i2 = vm.indices[t * 3U + 2U];
            const auto& p0 = vm.positions[i0];
            const auto& p1 = vm.positions[i1];
            const auto& p2 = vm.positions[i2];
            const float ex = p1.x - p0.x, ey = p1.y - p0.y, ez = p1.z - p0.z;
            const float fx = p2.x - p0.x, fy = p2.y - p0.y, fz = p2.z - p0.z;
            const float nx = ey * fz - ez * fy;
            const float ny = ez * fx - ex * fz;
            const float nz = ex * fy - ey * fx;
            const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len > 1.0e-12f) {
                faceNormals[t] = {nx / len, ny / len, nz / len};
                faceAreas[t] = 0.5f * len;
            } else {
                faceNormals[t] = {0.0f, 1.0f, 0.0f};
                faceAreas[t] = 0.0f;
            }
            posFaces[vertPosGroup[i0]].push_back(static_cast<std::uint32_t>(t));
            posFaces[vertPosGroup[i1]].push_back(static_cast<std::uint32_t>(t));
            posFaces[vertPosGroup[i2]].push_back(static_cast<std::uint32_t>(t));
        }

        constexpr float kCosCrease = 0.7431448f; // cos(42 deg)
        const bool hasUvs = !vm.uv_sets.empty() && vm.uv_sets[0].size() == vm.positions.size();
        const bool hasColors = vm.colors.size() == vm.positions.size();

        std::vector<vortex::Vec3> outPos;
        std::vector<vortex::Vec3> outNorm;
        std::vector<vortex::Vec2> outUv;
        std::vector<vortex::Vec4> outCol;
        std::vector<std::uint32_t> outIdx;
        outPos.reserve(triCount * 3U);
        outNorm.reserve(triCount * 3U);
        if (hasUvs) outUv.reserve(triCount * 3U);
        if (hasColors) outCol.reserve(triCount * 3U);
        outIdx.reserve(triCount * 3U);

        // Deduplicate (origVert, quantizedNormal) to keep vertex buffers compact and preserve UV seams
        std::unordered_map<std::uint64_t, std::uint32_t> splitMap;
        splitMap.reserve(vm.positions.size() * 2U);

        for (std::size_t t = 0; t < triCount; ++t) {
            const auto& fn = faceNormals[t];
            for (int c = 0; c < 3; ++c) {
                const std::uint32_t vi = vm.indices[t * 3U + static_cast<std::size_t>(c)];
                float sx = 0.0f, sy = 0.0f, sz = 0.0f;
                for (const std::uint32_t adjT : posFaces[vertPosGroup[vi]]) {
                    const auto& an = faceNormals[adjT];
                    const float d = fn.x * an.x + fn.y * an.y + fn.z * an.z;
                    if (d >= kCosCrease) {
                        const float w = faceAreas[adjT];
                        sx += an.x * w;
                        sy += an.y * w;
                        sz += an.z * w;
                    }
                }
                const float sl = std::sqrt(sx * sx + sy * sy + sz * sz);
                const vortex::Vec3 nrm = (sl > 1.0e-12f) ? vortex::Vec3{sx / sl, sy / sl, sz / sl} : fn;
                const auto qx = static_cast<std::uint64_t>(std::lround(nrm.x * 512.0f) + 1024) & 0x7FFULL;
                const auto qy = static_cast<std::uint64_t>(std::lround(nrm.y * 512.0f) + 1024) & 0x7FFULL;
                const auto qz = static_cast<std::uint64_t>(std::lround(nrm.z * 512.0f) + 1024) & 0x7FFULL;
                const std::uint64_t key = (static_cast<std::uint64_t>(vi) << 33U) | (qx << 22U) | (qy << 11U) | qz;
                auto [it, inserted] = splitMap.emplace(key, static_cast<std::uint32_t>(outPos.size()));
                if (inserted) {
                    outPos.push_back(vm.positions[vi]);
                    outNorm.push_back(nrm);
                    if (hasUvs) outUv.push_back(vm.uv_sets[0][vi]);
                    if (hasColors) outCol.push_back(vm.colors[vi]);
                }
                outIdx.push_back(it->second);
            }
        }
        vm.positions = std::move(outPos);
        vm.normals = std::move(outNorm);
        if (hasUvs) vm.uv_sets[0] = std::move(outUv);
        if (hasColors) vm.colors = std::move(outCol);
        vm.indices = std::move(outIdx);
    };

    // Meshes, Volumes & Instances
    for (const auto& item : config.items) {
        if (std::holds_alternative<stucanvas::modeling::Volume3d>(item.geometry)) {
            const auto& vol = std::get<stucanvas::modeling::Volume3d>(item.geometry);
            if (vol.empty()) continue;
            const std::uint32_t vw = vol.width();
            const std::uint32_t vh = vol.height();
            const std::uint32_t vd = vol.depth();
            const auto bmin = vol.boundsMin();
            const auto bmax = vol.boundsMax();
            const double vx = (bmax.x - bmin.x) / static_cast<double>(vw);
            const double vy = (bmax.y - bmin.y) / static_cast<double>(vh);
            const double vz = (bmax.z - bmin.z) / static_cast<double>(vd);

            const auto& dens = vol.density();
            const std::uint32_t matId = (item.overrideMaterialId != 0U) ? item.overrideMaterialId : vol.art().materialId;
            const auto* inlineVm = (item.overrideMaterialId == 0U && vol.art().inlineVolume.has_value())
                ? &*vol.art().inlineVolume : nullptr;
            const auto* volumeMat = (inlineVm != nullptr) ? inlineVm : art.findVolumeMaterial(matId);
            const bool homogeneous_volume =
                volumeMat != nullptr && volumeMat->kind == stucanvas::art::VolumeKind::Homogeneous;

            auto acquireCachedVolume = [&](std::uint32_t dimX, std::uint32_t dimY, std::uint32_t dimZ,
                                           double voxX, double voxY, double voxZ,
                                           const float* srcFloats, std::size_t floatCount,
                                           std::uint64_t channelSalt) -> vortex::Id {
                vortex::VolumeAsset va{};
                va.format = vortex::VolumeFormat::DenseGrid;
                va.bounds_min = {static_cast<float>(bmin.x), static_cast<float>(bmin.y), static_cast<float>(bmin.z)};
                va.bounds_max = {static_cast<float>(bmax.x), static_cast<float>(bmax.y), static_cast<float>(bmax.z)};
                va.voxel_size = {static_cast<float>(voxX), static_cast<float>(voxY), static_cast<float>(voxZ)};
                va.dim_x = dimX;
                va.dim_y = dimY;
                va.dim_z = dimZ;
                stucanvas::reflect::ReflectHasher rh;
                rh.add(channelSalt);
                // Reflect the exact uploaded metadata, including voxel spacing.
                rh.addExcluding<"id", "data">(va);
                rh.add(floatCount);
                if (floatCount > 0U) rh.bytes(srcFloats, floatCount * sizeof(float));
                const std::uint64_t h = rh.finish64();

                auto it = vortexVolumeCache.find(h);
                if (it == vortexVolumeCache.end()) {
                    va.id = nextVortexVolumeAssetId++;
                    va.data.resize(floatCount * sizeof(float));
                    if (floatCount > 0U) std::memcpy(va.data.data(), srcFloats, va.data.size());
                    it = vortexVolumeCache.emplace(h, CachedVortexVolume{std::move(va), vortexCacheEpoch}).first;
                } else {
                    it->second.lastUsedEpoch = vortexCacheEpoch;
                }
                const vortex::Id id = it->second.asset.id;
                if (frameVolumeIds.insert(id).second) {
                    scene->resource_pool.volumes.push_back(it->second.asset);
                }
                return id;
            };

            const float one = 1.0f;
            const vortex::Id volResId = homogeneous_volume
                ? acquireCachedVolume(1U, 1U, 1U, bmax.x - bmin.x, bmax.y - bmin.y, bmax.z - bmin.z, &one, 1U, 1ULL)
                : acquireCachedVolume(vw, vh, vd, vx, vy, vz, dens.data(), dens.size(), 1ULL);

            vortex::Id tempResId = 0U;
            const auto& temp = vol.temperature();
            if (temp.size() == dens.size() && !temp.empty()) {
                tempResId = acquireCachedVolume(vw, vh, vd, vx, vy, vz, temp.data(), temp.size(), 2ULL);
            }

            vortex::Id flameResId = 0U;
            const auto& flame = vol.flame();
            if (flame.size() == dens.size() && !flame.empty()) {
                flameResId = acquireCachedVolume(vw, vh, vd, vx, vy, vz, flame.data(), flame.size(), 3ULL);
            }

            const vortex::Id profId = resolveArtProfile(matId, volResId, tempResId, flameResId, nullptr, nullptr, inlineVm);

            vortex::RenderInstance inst{};
            inst.id = static_cast<vortex::Id>(scene->binding.instances.size() + 1U);
            inst.target = vortex::VolumeInstance{.volume_id = volResId, .art_profile_id = profId};
            const auto& mc = item.modelMatrixColMajor.cols;
            inst.transform_row_major = vortex::Mat4{{
                static_cast<float>(mc[0]), static_cast<float>(mc[4]), static_cast<float>(mc[8]),  static_cast<float>(mc[12]),
                static_cast<float>(mc[1]), static_cast<float>(mc[5]), static_cast<float>(mc[9]),  static_cast<float>(mc[13]),
                static_cast<float>(mc[2]), static_cast<float>(mc[6]), static_cast<float>(mc[10]), static_cast<float>(mc[14]),
                static_cast<float>(mc[3]), static_cast<float>(mc[7]), static_cast<float>(mc[11]), static_cast<float>(mc[15]),
            }};
            inst.visibility.cast_shadow = item.castShadows;
            inst.visibility.visible_to_camera = item.visibleToCamera;
            inst.visibility.visible_to_diffuse = item.visibleToDiffuse;
            inst.visibility.visible_to_glossy = item.visibleToGlossy;
            inst.visibility.visible_to_transmission = item.visibleToTransmission;
            inst.visibility.visible_to_volume = item.visibleToVolume;
            inst.visibility.is_shadow_catcher = item.isShadowCatcher;
            scene->binding.instances.push_back(std::move(inst));
            continue;
        }
        if (!std::holds_alternative<stucanvas::modeling::Mesh3d>(item.geometry) &&
            !std::holds_alternative<stucanvas::modeling::Brep3d>(item.geometry)) {
            continue;
        }
        const stucanvas::modeling::Mesh3d* meshPtr = nullptr;
        if (std::holds_alternative<stucanvas::modeling::Brep3d>(item.geometry)) {
            const auto& brep = std::get<stucanvas::modeling::Brep3d>(item.geometry);
            const std::uint64_t bKey = (static_cast<std::uint64_t>(brep.backendShapeId()) << 32U) ^
                                       static_cast<std::uint64_t>(brep.art().materialId);
            auto bit = vortexBrepTessCache.find(bKey);
            if (bit == vortexBrepTessCache.end()) {
                bit = vortexBrepTessCache.emplace(
                    bKey, CachedBrepTessellation{brep, brep.tessellate(), vortexCacheEpoch}).first;
            } else {
                bit->second.lastUsedEpoch = vortexCacheEpoch;
            }
            meshPtr = &bit->second.mesh;
        } else {
            meshPtr = &std::get<stucanvas::modeling::Mesh3d>(item.geometry);
        }
        const stucanvas::modeling::Mesh3d& mesh = *meshPtr;
        if (mesh.rawPositions().empty() || mesh.indices().empty()) continue;

        const auto& vcols = !item.customVertexColors.empty() ? item.customVertexColors : mesh.vertexColors();
        const auto& effectiveUvs = !item.customUvs.empty() ? item.customUvs : mesh.uvs();
        const std::uint64_t meshHash = hashMeshContent(mesh, effectiveUvs, item.customNormals, vcols);
        auto mit = vortexMeshCache.find(meshHash);
        if (mit == vortexMeshCache.end()) {
            const auto posVec = mesh.positions();
            const auto& idxVec = mesh.indices();
            vortex::MeshAsset vm{};
            vm.id = nextVortexMeshAssetId++;
            const std::size_t vCount = posVec.size() / 3U;
            vm.positions.reserve(vCount);
            for (std::size_t vi = 0; vi < vCount; ++vi) {
                vm.positions.push_back({
                    static_cast<float>(posVec[vi * 3U + 0U]),
                    static_cast<float>(posVec[vi * 3U + 1U]),
                    static_cast<float>(posVec[vi * 3U + 2U]),
                });
            }
            if (!effectiveUvs.empty() && effectiveUvs.size() == vCount * 2U) {
                std::vector<vortex::Vec2> uvs(vCount);
                for (std::size_t vi = 0; vi < vCount; ++vi) {
                    uvs[vi] = {effectiveUvs[vi * 2U], effectiveUvs[vi * 2U + 1U]};
                }
                vm.uv_sets.push_back(std::move(uvs));
            }
            if (!vcols.empty() && vcols.size() == vCount * 4U) {
                vm.colors.reserve(vCount);
                for (std::size_t vi = 0; vi < vCount; ++vi) {
                    vm.colors.push_back({vcols[vi * 4U], vcols[vi * 4U + 1U], vcols[vi * 4U + 2U], vcols[vi * 4U + 3U]});
                }
            }
            vm.indices = idxVec;
            if (!item.customNormals.empty() && item.customNormals.size() == vCount * 3U) {
                vm.normals.reserve(vCount);
                for (std::size_t vi = 0; vi < vCount; ++vi) {
                    vm.normals.push_back({
                        item.customNormals[vi * 3U + 0U],
                        item.customNormals[vi * 3U + 1U],
                        item.customNormals[vi * 3U + 2U],
                    });
                }
            } else {
                buildAutoCreaseNormals(vm);
            }
            mit = vortexMeshCache.emplace(meshHash, CachedVortexMesh{std::move(vm), vortexCacheEpoch}).first;
        } else {
            mit->second.lastUsedEpoch = vortexCacheEpoch;
        }

        const vortex::MeshAsset& cachedMesh = mit->second.asset;
        const vortex::Id meshId = cachedMesh.id;
        const std::uint32_t triCount = static_cast<std::uint32_t>(cachedMesh.indices.size() / 3U);
        if (frameMeshIds.insert(meshId).second) {
            scene->resource_pool.meshes.push_back(cachedMesh);
        }

        const std::uint32_t matId = (item.overrideMaterialId != 0U) ? item.overrideMaterialId : mesh.art().materialId;
        const stucanvas::art::OpenPbrMaterialNode* inlineOm = nullptr;
        const stucanvas::art::AnimeMaterialNode* inlineAm = nullptr;
        if (item.overrideMaterialId == 0U) {
            if (mesh.art().inlineOpenPbr.has_value()) inlineOm = &*mesh.art().inlineOpenPbr;
            else if (mesh.art().inlineAnime.has_value()) inlineAm = &*mesh.art().inlineAnime;
            else if (std::holds_alternative<stucanvas::modeling::Brep3d>(item.geometry)) {
                const auto& bArt = std::get<stucanvas::modeling::Brep3d>(item.geometry).art();
                if (bArt.inlineOpenPbr.has_value()) inlineOm = &*bArt.inlineOpenPbr;
                else if (bArt.inlineAnime.has_value()) inlineAm = &*bArt.inlineAnime;
            }
        }
        const vortex::Id profId = resolveArtProfile(matId, 0U, 0U, 0U, inlineOm, inlineAm, nullptr);

        vortex::RenderInstance inst{};
        inst.id = static_cast<vortex::Id>(scene->binding.instances.size() + 1U);
        inst.target = vortex::MeshBinding{
            .mesh_id = meshId,
            .slices = {vortex::MeshSlice{.first_triangle = 0U, .triangle_count = triCount, .art_profile_id = profId}},
        };
        const auto& mc = item.modelMatrixColMajor.cols;
        inst.transform_row_major = vortex::Mat4{{
            static_cast<float>(mc[0]), static_cast<float>(mc[4]), static_cast<float>(mc[8]),  static_cast<float>(mc[12]),
            static_cast<float>(mc[1]), static_cast<float>(mc[5]), static_cast<float>(mc[9]),  static_cast<float>(mc[13]),
            static_cast<float>(mc[2]), static_cast<float>(mc[6]), static_cast<float>(mc[10]), static_cast<float>(mc[14]),
            static_cast<float>(mc[3]), static_cast<float>(mc[7]), static_cast<float>(mc[11]), static_cast<float>(mc[15]),
        }};
        inst.visibility.cast_shadow = item.castShadows;
        inst.visibility.visible_to_camera = item.visibleToCamera;
        inst.visibility.visible_to_diffuse = item.visibleToDiffuse;
        inst.visibility.visible_to_glossy = item.visibleToGlossy;
        inst.visibility.visible_to_transmission = item.visibleToTransmission;
        inst.visibility.visible_to_volume = item.visibleToVolume;
        inst.visibility.is_shadow_catcher = item.isShadowCatcher;
        inst.object_id_aov = item.objectPassId;
        scene->binding.instances.push_back(std::move(inst));
    }

    // EpochGC deferred reclamation of stale cached meshes/volumes/breps
    sweepVortexCacheEpochGC();

    // Lights
    const auto makeLightMatrix = [](const std::array<double, 3>& direction,
                                    const std::array<double, 3>& position) {
        vortex::Mat4 mat{};
        const double dx = direction[0];
        const double dy = direction[1];
        const double dz = direction[2];
        const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double fx = (len > 1.0e-8) ? (dx / len) : 0.0;
        const double fy = (len > 1.0e-8) ? (dy / len) : 0.0;
        const double fz = (len > 1.0e-8) ? (dz / len) : -1.0;
        const double zx = -fx, zy = -fy, zz = -fz;
        const double ux = (std::abs(zy) < 0.99) ? 0.0 : 1.0;
        const double uy = (std::abs(zy) < 0.99) ? 1.0 : 0.0;
        const double uz = 0.0;
        double xx = uy * zz - uz * zy;
        double xy = uz * zx - ux * zz;
        double xz = ux * zy - uy * zx;
        const double xLen = std::sqrt(xx * xx + xy * xy + xz * xz);
        if (xLen > 1.0e-8) { xx /= xLen; xy /= xLen; xz /= xLen; }
        const double yx = zy * xz - zz * xy;
        const double yy = zz * xx - zx * xz;
        const double yz = zx * xy - zy * xx;
        auto& m = mat.row_major_values;
        m[0] = static_cast<float>(xx); m[1] = static_cast<float>(yx); m[2]  = static_cast<float>(zx);
        m[4] = static_cast<float>(xy); m[5] = static_cast<float>(yy); m[6]  = static_cast<float>(zy);
        m[8] = static_cast<float>(xz); m[9] = static_cast<float>(yz); m[10] = static_cast<float>(zz);
        m[3]  = static_cast<float>(position[0]);
        m[7]  = static_cast<float>(position[1]);
        m[11] = static_cast<float>(position[2]);
        return mat;
    };
    for (const auto& l : sceneSettings.lights) {
        vortex::Light vl{};
        vl.id = static_cast<vortex::Id>(scene->light_pool.lights.size() + 1U);
        vl.color_linear_rgb = {l.colorLinearRgb[0], l.colorLinearRgb[1], l.colorLinearRgb[2]};
        vl.intensity_in_unit = static_cast<float>(l.intensityInSelectedUnit);
        vl.intensity_unit = static_cast<vortex::LightUnit>(l.unit);
        vl.use_color_temperature = l.useColorTemperature;
        vl.temperature_kelvin = l.temperatureKelvin;
        vl.normalize_by_area_enabled = l.normalizeByAreaEnabled;
        vl.mis_enabled = l.misEnabled;
        vl.texture_id = hasTexture(l.textureId) ? resolveTex(l.textureId) : 0U;
        vl.ies_profile_id = static_cast<vortex::Id>(l.iesId);
        vl.light_group_aov = l.lightGroupAov;
        vl.visibility.cast_shadow = l.castShadows;
        vl.visibility.visible_to_camera = l.visibleToCamera;
        vl.visibility.visible_to_diffuse = l.visibleToDiffuse;
        vl.visibility.visible_to_glossy = l.visibleToGlossy;
        vl.visibility.visible_to_transmission = l.visibleToTransmission;
        vl.visibility.visible_to_volume = l.visibleToVolume;
        vl.transform_row_major = makeLightMatrix(l.travelDirection, l.positionMeters);
        if (l.useMotion) {
            vl.end_transform_row_major = makeLightMatrix(l.endTravelDirection, l.endPositionMeters);
        }
        if (l.kind == LightKind::Point) {
            vl.shape = vortex::PointLight{.radius_meters = l.radiusMeters};
        } else if (l.kind == LightKind::Spot) {
            const float outer_rad = std::max(l.spotOuterConeRad, 1.0e-4f);
            const float inner_rad = std::clamp(l.spotInnerConeRad, 0.0f, outer_rad);
            const float inner_cone_falloff_fraction = std::clamp((outer_rad - inner_rad) / outer_rad, 0.0f, 1.0f);
            vl.shape = vortex::SpotLight{
                .radius_meters = l.radiusMeters,
                .outer_cone_angle_degrees = outer_rad * (180.0f / 3.14159265f),
                .inner_cone_falloff_fraction = inner_cone_falloff_fraction,
            };
        } else if (l.kind == LightKind::Area) {
            vl.shape = vortex::AreaLight{
                .shape = static_cast<vortex::AreaShape>(l.areaShape),
                .size_xy_meters = {l.areaSizeXyMeters[0], l.areaSizeXyMeters[1]},
                .spread_angle_degrees = std::clamp(l.areaSpreadAngleDeg, 1.0f, 180.0f),
            };
        } else if (l.kind == LightKind::Laser) {
            vl.shape = vortex::LaserLight{
                .beam_radius_meters = l.laserBeamRadiusMeters,
                .divergence_angle_degrees = l.laserDivergenceDeg,
            };
        } else {
            vl.shape = vortex::DirectionalLight{
                .angular_diameter_degrees = l.directionalAngularDiameterDeg,
            };
        }
        scene->light_pool.lights.push_back(std::move(vl));
    }

    const auto target = acquireExternalVortexImage(width, height);
    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderVortex3D;
    task.target = target;
    task.vortexScene = std::move(scene);
    task.assignedTimeline = ++nextTimelineVal;
    if (pendingTasks.size() == pendingTasks.capacity()) {
        pendingTasks.reserve(pendingTasks.size() + std::max<std::size_t>(1U, pendingTasks.size() / 2U));
    }
    pendingTasks.push_back(std::move(task));
    return target;
}


} // namespace stucanvas::graphics
