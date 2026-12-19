cmake_minimum_required(VERSION 4.0)

set(CMAKE_LINKER_TYPE MOLD CACHE STRING "Required linker")
project(StuCanvasReborn VERSION 0.1.0 LANGUAGES C CXX CUDA)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CUDA_STANDARD 23)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES ON)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Optimized default build type" FORCE)
endif()

option(STUCANVAS_BUILD_TESTS "Build backend tests" ON)
option(STUCANVAS_BUILD_RUST_FFI "Build the Rust FFI library" ON)

if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    message(FATAL_ERROR "StuCanvas-Reborn requires Clang or GCC")
endif()

find_program(MOLD_EXECUTABLE mold REQUIRED)
find_package(TBB 2023.2.0 EXACT CONFIG REQUIRED COMPONENTS tbb)
find_package(OpenCASCADE 7.9.3 EXACT CONFIG REQUIRED COMPONENTS FoundationClasses ModelingData ModelingAlgorithms)
find_package(CGAL 6.2.1 EXACT CONFIG REQUIRED)
find_package(manifold 3.4.1 EXACT CONFIG REQUIRED)
list(APPEND CMAKE_MODULE_PATH "/usr/lib/cmake/OpenVDB")
find_package(OpenVDB REQUIRED)
find_package(SDL3 REQUIRED)
find_package(cpptrace CONFIG REQUIRED)
find_package(Boost REQUIRED)
find_path(XXHASH_INCLUDE_DIR NAMES xxhash.h REQUIRED)

option(STUCANVAS_ENABLE_LTO "Enable interprocedural optimization (LTO)" OFF)
if(STUCANVAS_ENABLE_LTO)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        add_compile_options(-O3 $<$<COMPILE_LANGUAGE:CXX>:-flto=full>)
        add_link_options(-fuse-ld=mold -flto=full)
    elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        add_compile_options(-O3 -flto=auto -fuse-linker-plugin)
        add_link_options(-fuse-ld=mold -flto=auto)
    endif()
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
    set(INTERPROCEDURAL_OPTIMIZATION ON CACHE BOOL "" FORCE)
else()
    add_compile_options(-O3)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" OR CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        add_link_options(-fuse-ld=mold)
    endif()
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
    set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
endif()

option(STUCANVAS_USE_PREBUILT_PHYSICS "Use prebuilt Jolt/Box2D/IPC static libraries when available" ON)
set(_SC_PREBUILT_PHYS_DIR "${CMAKE_SOURCE_DIR}/third_party/prebuilt_physics")
if(STUCANVAS_USE_PREBUILT_PHYSICS
   AND EXISTS "${_SC_PREBUILT_PHYS_DIR}/lib/libJolt.a"
   AND EXISTS "${_SC_PREBUILT_PHYS_DIR}/lib/libbox2d.a"
   AND EXISTS "${_SC_PREBUILT_PHYS_DIR}/lib/libipc_toolkit.a")
    message(STATUS "Using prebuilt Jolt / Box2D / IPC-Toolkit static archives from ${_SC_PREBUILT_PHYS_DIR}")
    set(_SC_PHYS_PREBUILT TRUE)
else()
    set(_SC_PHYS_PREBUILT FALSE)
    # Third-party physics engines (MIT): Jolt Physics (3D) & Box2D v3 (2D)
    set(OVERRIDE_CXX_FLAGS OFF CACHE BOOL "" FORCE)
    set(CPP_EXCEPTIONS_ENABLED ON CACHE BOOL "" FORCE)
    set(CPP_RTTI_ENABLED ON CACHE BOOL "" FORCE)
    set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
    set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
    set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
    set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
    set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
    add_subdirectory(third_party/jolt/Build EXCLUDE_FROM_ALL)

    set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
    set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
    set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
    set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)
    set(BOX2D_VALIDATE OFF CACHE BOOL "" FORCE)
    add_subdirectory(third_party/box2d EXCLUDE_FROM_ALL)
    set_target_properties(box2d PROPERTIES INTERPROCEDURAL_OPTIMIZATION OFF)

    # Third-party IPC contact/cloth toolkit (MIT): isolated behind stucanvas_physics_backends (PRIVATE)
    # with Abseil/CUDA/Tests/Python disabled to avoid ABI or symbol conflicts.
    set(_SC_SAVED_SCAN_MODULES ${CMAKE_CXX_SCAN_FOR_MODULES})
    set(CMAKE_CXX_SCAN_FOR_MODULES OFF)
    set(IPC_TOOLKIT_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(IPC_TOOLKIT_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
    set(IPC_TOOLKIT_WITH_CUDA OFF CACHE BOOL "" FORCE)
    set(IPC_TOOLKIT_WITH_ABSEIL OFF CACHE BOOL "" FORCE)
    set(IPC_TOOLKIT_WITH_FILIB OFF CACHE BOOL "" FORCE)
    set(IPC_TOOLKIT_WITH_MESHFEM_SPARSE OFF CACHE BOOL "" FORCE)
    set(IPC_TOOLKIT_WITH_CCACHE OFF CACHE BOOL "" FORCE)
    add_subdirectory(third_party/ipc-toolkit EXCLUDE_FROM_ALL)
    set(CMAKE_CXX_SCAN_FOR_MODULES ${_SC_SAVED_SCAN_MODULES})
endif()

add_compile_options(
    -ffile-prefix-map=${CMAKE_SOURCE_DIR}=.
    -fdebug-prefix-map=${CMAKE_SOURCE_DIR}=.
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)

add_library(stucanvas_physics_backends STATIC
    src/physics_backends.cpp
)
target_include_directories(stucanvas_physics_backends SYSTEM PRIVATE
    "${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/include/nvflow"
    "${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/include/nvflowext"
)
target_compile_definitions(stucanvas_physics_backends PRIVATE
    STUCANVAS_NVFLOW_LIB_DIR="${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/_build/linux-x86_64/release"
)
if(_SC_PHYS_PREBUILT)
    target_include_directories(stucanvas_physics_backends SYSTEM PRIVATE
        "${CMAKE_SOURCE_DIR}/third_party/jolt"
        "${CMAKE_SOURCE_DIR}/third_party/box2d/include"
        "${CMAKE_SOURCE_DIR}/third_party/ipc-toolkit/src"
        "${_SC_PREBUILT_PHYS_DIR}/include"
    )
    target_compile_options(stucanvas_physics_backends PRIVATE -march=native)
    target_compile_definitions(stucanvas_physics_backends PRIVATE
        EIGEN_DONT_VECTORIZE=1
        JPH_DEBUG_RENDERER
        JPH_OBJECT_LAYER_BITS=16
        JPH_OBJECT_STREAM
        JPH_PROFILE_ENABLED
        JPH_USE_AVX
        JPH_USE_AVX2
        JPH_USE_CPU_COMPUTE
        JPH_USE_F16C
        JPH_USE_FMADD
        JPH_USE_LZCNT
        JPH_USE_SSE4_1
        JPH_USE_SSE4_2
        JPH_USE_TZCNT
        SPDLOG_COMPILED_LIB
    )
    target_link_libraries(stucanvas_physics_backends PRIVATE
        "${_SC_PREBUILT_PHYS_DIR}/lib/libJolt.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libbox2d.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libipc_toolkit.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libpredicates.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libtight_inclusion.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libscalable_ccd.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libspdlog.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libTinyAD.a"
        "${_SC_PREBUILT_PHYS_DIR}/lib/libgeogram_multi_precision.a"
        TBB::tbb
        ${CMAKE_DL_LIBS}
    )
else()
    target_link_libraries(stucanvas_physics_backends PRIVATE Jolt box2d ipc::toolkit ${CMAKE_DL_LIBS})
endif()

add_library(stucanvas_geometry_backends STATIC
    src/geometry_occt.cpp
    src/geometry_cgal_ops.cpp
    src/geometry_manifold_ops.cpp
    src/geometry_openvdb_ops.cpp
    src/geometry_artistic_mesh_ops.cpp
)
target_include_directories(stucanvas_geometry_backends PRIVATE ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(stucanvas_geometry_backends PRIVATE
    TBB::tbb CGAL::CGAL manifold::manifold OpenVDB::openvdb
    ${OpenCASCADE_FoundationClasses_LIBRARIES}
    ${OpenCASCADE_ModelingData_LIBRARIES}
    ${OpenCASCADE_ModelingAlgorithms_LIBRARIES}
    TKDESTEP
    TKXSBase
)

find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(STUCANVAS_SLANGC "${CMAKE_SOURCE_DIR}/third_party/slang/bin/slangc")
set(STUCANVAS_BLEND_SLANG "${CMAKE_SOURCE_DIR}/src/shaders/image_blend.slang")
set(STUCANVAS_BLEND_SPV "${CMAKE_BINARY_DIR}/generated/image_blend.spv")
set(STUCANVAS_BLEND_HDR "${CMAKE_BINARY_DIR}/generated/image_blend_spv.h")
set(STUCANVAS_NV12_SLANG "${CMAKE_SOURCE_DIR}/src/shaders/rgba_to_nv12.slang")
set(STUCANVAS_NV12_SPV "${CMAKE_BINARY_DIR}/generated/rgba_to_nv12.spv")
set(STUCANVAS_NV12_HDR "${CMAKE_BINARY_DIR}/generated/rgba_to_nv12_spv.h")

set(STUCANVAS_EXTRA_SHADER_HDRS "")
function(stucanvas_add_slang_stage SLANG_FILE STAGE ENTRY OUT_BASE SYMBOL_NAME)
    set(SPV_OUT "${CMAKE_BINARY_DIR}/generated/${OUT_BASE}.spv")
    set(HDR_OUT "${CMAKE_BINARY_DIR}/generated/${OUT_BASE}_spv.h")
    add_custom_command(
        OUTPUT "${SPV_OUT}" "${HDR_OUT}"
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_BINARY_DIR}/generated"
        COMMAND ${STUCANVAS_SLANGC} "${CMAKE_SOURCE_DIR}/${SLANG_FILE}" -target spirv -profile spirv_1_5 -entry ${ENTRY} -stage ${STAGE} -o "${SPV_OUT}"
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.py" "${SPV_OUT}" "${HDR_OUT}" "${SYMBOL_NAME}"
        DEPENDS "${CMAKE_SOURCE_DIR}/${SLANG_FILE}" "${CMAKE_SOURCE_DIR}/cmake/spv_to_header.py"
        VERBATIM
    )
    list(APPEND STUCANVAS_EXTRA_SHADER_HDRS "${HDR_OUT}")
    set(STUCANVAS_EXTRA_SHADER_HDRS "${STUCANVAS_EXTRA_SHADER_HDRS}" PARENT_SCOPE)
endfunction()

stucanvas_add_slang_stage("src/shaders/scanvas_sdf_points.slang" vertex vertexMain scanvas_sdf_points_vert kScanvasSdfPointsVertSpirv)
stucanvas_add_slang_stage("src/shaders/scanvas_sdf_points.slang" fragment fragmentMain scanvas_sdf_points_frag kScanvasSdfPointsFragSpirv)
stucanvas_add_slang_stage("src/shaders/scanvas_sdf_lines.slang" vertex vertexMain scanvas_sdf_lines_vert kScanvasSdfLinesVertSpirv)
stucanvas_add_slang_stage("src/shaders/scanvas_sdf_lines.slang" fragment fragmentMain scanvas_sdf_lines_frag kScanvasSdfLinesFragSpirv)
stucanvas_add_slang_stage("src/shaders/scanvas_mesh.slang" vertex vertexMain scanvas_mesh_vert kScanvasMeshVertSpirv)
stucanvas_add_slang_stage("src/shaders/scanvas_mesh.slang" fragment fragmentMain scanvas_mesh_frag kScanvasMeshFragSpirv)
stucanvas_add_slang_stage("src/shaders/scanvas_path_sample.slang" compute computeMain scanvas_path_sample kScanvasPathSampleSpirv)
set(VORTEX_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/vortex EXCLUDE_FROM_ALL)

stucanvas_add_slang_stage("src/shaders/scanvas_path_fill.slang" vertex vertexMain scanvas_path_fill_vert kScanvasPathFillVertSpirv)
stucanvas_add_slang_stage("src/shaders/scanvas_path_fill.slang" fragment fragmentMain scanvas_path_fill_frag kScanvasPathFillFragSpirv)

add_custom_command(
    OUTPUT ${STUCANVAS_BLEND_SPV} ${STUCANVAS_BLEND_HDR}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/generated
    COMMAND ${STUCANVAS_SLANGC} ${STUCANVAS_BLEND_SLANG} -target spirv -profile spirv_1_5 -entry computeMain -stage compute -o ${STUCANVAS_BLEND_SPV}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/cmake/spv_to_header.py ${STUCANVAS_BLEND_SPV} ${STUCANVAS_BLEND_HDR} kImageBlendSpirv
    DEPENDS ${STUCANVAS_BLEND_SLANG} ${CMAKE_SOURCE_DIR}/cmake/spv_to_header.py
    VERBATIM
)
add_custom_command(
    OUTPUT ${STUCANVAS_NV12_SPV} ${STUCANVAS_NV12_HDR}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/generated
    COMMAND ${STUCANVAS_SLANGC} ${STUCANVAS_NV12_SLANG} -target spirv -profile spirv_1_5 -entry computeMain -stage compute -o ${STUCANVAS_NV12_SPV}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/cmake/spv_to_header.py ${STUCANVAS_NV12_SPV} ${STUCANVAS_NV12_HDR} kRgbaToNv12Spirv
    DEPENDS ${STUCANVAS_NV12_SLANG} ${CMAKE_SOURCE_DIR}/cmake/spv_to_header.py
    VERBATIM
)
add_custom_target(stucanvas_slang_shaders DEPENDS ${STUCANVAS_BLEND_HDR} ${STUCANVAS_NV12_HDR} ${STUCANVAS_EXTRA_SHADER_HDRS})

add_library(stucanvas_backend
    src/stucanvas.algebra.cpp
    src/stucanvas.backend.cpp
    src/stucanvas.geometry.cpp
    src/stucanvas.geometry.svgx.cpp
    src/stucanvas.geometry.vector_path.cpp
    src/stucanvas.art.cpp
    src/stucanvas.svgx.cpp
    src/stucanvas.graphics.cpp
    src/stucanvas.sound.cpp
    src/stucanvas.physics.cpp
    src/stucanvas.vma_impl.cpp
    src/stucanvas.stb_impl.cpp
    src/stucanvas.ffmpeg_impl.cpp
)
add_dependencies(stucanvas_backend stucanvas_slang_shaders)
target_sources(stucanvas_backend
    PUBLIC
        FILE_SET CXX_MODULES
        BASE_DIRS src
        FILES
            src/stucanvas.cppm
            src/stucanvas.algebra.cppm
            src/stucanvas.backend.cppm
            src/stucanvas.geometry.cppm
            src/stucanvas.art.cppm
            src/stucanvas.svgx.cppm
            src/stucanvas.graphics.cppm
            src/stucanvas.sound.cppm
            src/stucanvas.physics.cppm
)
set_source_files_properties(src/stucanvas.stb_impl.cpp src/stucanvas.vma_impl.cpp PROPERTIES COMPILE_FLAGS "-w")
set_target_properties(stucanvas_backend PROPERTIES CXX_SCAN_FOR_MODULES ON)
target_include_directories(stucanvas_backend
    SYSTEM PUBLIC
        ${CMAKE_SOURCE_DIR}/third_party/StuPlot/include
    SYSTEM PRIVATE
        ${CMAKE_SOURCE_DIR}/third_party/prebuilt_physics/include
        ${CMAKE_SOURCE_DIR}/third_party/skia
        ${Boost_INCLUDE_DIRS}
        ${XXHASH_INCLUDE_DIR}
        ${CMAKE_SOURCE_DIR}/third_party/vulkan-headers/include
        ${CMAKE_SOURCE_DIR}/third_party/vma/include
        ${CMAKE_SOURCE_DIR}/third_party/stb
    PRIVATE
        ${CMAKE_BINARY_DIR}/generated
)
target_compile_definitions(stucanvas_backend PRIVATE
    SK_GANESH
    SK_VULKAN
    STUCANVAS_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)

set(STUCANVAS_SKIA_OUT "${CMAKE_SOURCE_DIR}/third_party/skia/out/Release")
add_library(stucanvas_imgui STATIC
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_draw.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_tables.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_widgets.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/backends/imgui_impl_sdl3.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/backends/imgui_impl_vulkan.cpp
)
target_include_directories(stucanvas_imgui
    SYSTEM PUBLIC
        ${CMAKE_SOURCE_DIR}/third_party/imgui
        ${CMAKE_SOURCE_DIR}/third_party/imgui/backends
        ${CMAKE_SOURCE_DIR}/third_party/vulkan-headers/include
)
target_compile_options(stucanvas_imgui PRIVATE -w)
target_link_libraries(stucanvas_imgui
    PUBLIC
        SDL3::SDL3
        vulkan
)

target_link_libraries(stucanvas_backend
    PUBLIC
        TBB::tbb
        cpptrace::cpptrace
        stucanvas_imgui
        vortex::vortex
    PRIVATE
        stucanvas_geometry_backends
        stucanvas_physics_backends
        ${STUCANVAS_SKIA_OUT}/libskparagraph.a
        ${STUCANVAS_SKIA_OUT}/libskshaper.a
        ${STUCANVAS_SKIA_OUT}/libskunicode_icu.a
        ${STUCANVAS_SKIA_OUT}/libskunicode_core.a
        ${STUCANVAS_SKIA_OUT}/libsvg.a
        ${STUCANVAS_SKIA_OUT}/libskresources.a
        ${STUCANVAS_SKIA_OUT}/libskia.a
        ${STUCANVAS_SKIA_OUT}/libskcms.a
        ${STUCANVAS_SKIA_OUT}/libwuffs.a
        vulkan
        fontconfig
        freetype
        expat
        z
        png16
        icuuc
        icui18n
        harfbuzz
        jpeg
        webp
        webpdemux
        webpmux
        avformat
        avcodec
        swresample
        avutil
        SDL3::SDL3
)

if(STUCANVAS_BUILD_RUST_FFI)
    find_program(CARGO_EXECUTABLE cargo REQUIRED)
    set(STUCANVAS_RUST_TARGET_DIR "${CMAKE_BINARY_DIR}/rust-target")
    set(STUCANVAS_RUST_FFI_LIB "${STUCANVAS_RUST_TARGET_DIR}/release/libstucanvas_backend_ffi.a")
    add_custom_command(
        OUTPUT ${STUCANVAS_RUST_FFI_LIB}
        COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${STUCANVAS_RUST_TARGET_DIR}
                ${CARGO_EXECUTABLE} build --locked --release --offline
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/rust/ffi_backend
        DEPENDS
            ${CMAKE_SOURCE_DIR}/rust/ffi_backend/Cargo.toml
            ${CMAKE_SOURCE_DIR}/rust/ffi_backend/Cargo.lock
            ${CMAKE_SOURCE_DIR}/rust/ffi_backend/src/lib.rs
            ${CMAKE_SOURCE_DIR}/rust/ffi_backend/src/typst_world.rs
        VERBATIM
    )
    add_custom_target(stucanvas_rust_ffi DEPENDS ${STUCANVAS_RUST_FFI_LIB})
    add_dependencies(stucanvas_backend stucanvas_rust_ffi)
    target_link_libraries(stucanvas_backend PRIVATE ${STUCANVAS_RUST_FFI_LIB} ssl crypto dl pthread m)
endif()

if(STUCANVAS_BUILD_TESTS)
    enable_testing()
    add_executable(stucanvas_backend_tests tests/backend_tests.cpp)
    target_compile_options(stucanvas_backend_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_backend_tests PRIVATE stucanvas_backend)
    add_test(NAME stucanvas.backend COMMAND stucanvas_backend_tests)

    add_executable(stucanvas_geometry_tests tests/geometry_tests.cpp)
    target_compile_options(stucanvas_geometry_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_geometry_tests PRIVATE stucanvas_backend)
    add_test(NAME stucanvas.geometry COMMAND stucanvas_geometry_tests)

    add_executable(stucanvas_designated_initializers_tests tests/designated_initializers_tests.cpp)
    target_link_libraries(stucanvas_designated_initializers_tests PRIVATE stucanvas_backend)
    add_test(NAME stucanvas.designated_initializers COMMAND stucanvas_designated_initializers_tests)

    add_executable(stucanvas_svgx_write_preview tests/svgx_write_preview.cpp)
    target_link_libraries(stucanvas_svgx_write_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_svgx_js_code_video tests/svgx_js_code_video.cpp)
    target_link_libraries(stucanvas_svgx_js_code_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_typst_implicit_morph_warp_video tests/typst_implicit_morph_warp_video.cpp)
    target_link_libraries(stucanvas_typst_implicit_morph_warp_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_riemann_hypothesis_video tests/riemann_hypothesis_video.cpp)
    target_link_libraries(stucanvas_riemann_hypothesis_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_artistic_sculpt_preview tests/artistic_sculpt_preview.cpp)
    target_link_libraries(stucanvas_artistic_sculpt_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_crane_clay_preview tests/crane_clay_preview.cpp)
    target_link_libraries(stucanvas_crane_clay_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_ai_news_video tests/ai_news_video.cpp)
    target_link_libraries(stucanvas_ai_news_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_ref_recreation_video tests/ref_recreation_video.cpp)
    target_link_libraries(stucanvas_ref_recreation_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_sound_sync_2d_video tests/sound_sync_2d_video.cpp)
    target_link_libraries(stucanvas_sound_sync_2d_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_ed25519_video tests/ed25519_video.cpp)
    target_link_libraries(stucanvas_ed25519_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_astrolabe_preview tests/vortex_astrolabe_preview.cpp)
    target_link_libraries(stucanvas_vortex_astrolabe_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_drill_preview tests/vortex_drill_preview.cpp)
    target_link_libraries(stucanvas_vortex_drill_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_bushing_preview tests/vortex_bushing_preview.cpp)
    target_link_libraries(stucanvas_vortex_bushing_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_pumpjack_preview tests/vortex_pumpjack_preview.cpp)
    target_link_libraries(stucanvas_vortex_pumpjack_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_earth_preview tests/vortex_earth_preview.cpp)
    target_include_directories(stucanvas_vortex_earth_preview PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
    target_link_libraries(stucanvas_vortex_earth_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_earth_xian_la_video tests/vortex_earth_xian_la_video.cpp)
    target_include_directories(stucanvas_vortex_earth_xian_la_video PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
    target_link_libraries(stucanvas_vortex_earth_xian_la_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_volume_benchmark tests/vortex_volume_benchmark.cpp)
    target_link_libraries(stucanvas_vortex_volume_benchmark PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_volume_matrix tests/vortex_volume_matrix.cpp)
    target_link_libraries(stucanvas_vortex_volume_matrix PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_dlss_benchmark tests/vortex_dlss_benchmark.cpp)
    target_link_libraries(stucanvas_vortex_dlss_benchmark PRIVATE stucanvas_backend)

    add_executable(stucanvas_vortex_gltf_render third_party/vortex/tests/gltf_render_cli.cpp)
    target_include_directories(stucanvas_vortex_gltf_render PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
    target_link_libraries(stucanvas_vortex_gltf_render PRIVATE vortex::vortex)
endif()

option(STUCANVAS_BUILD_VIDEO1 "Build the video1 production renderer" OFF)
if(STUCANVAS_BUILD_VIDEO1)
    add_executable(stucanvas_heart_video video1/heart.cpp)
    target_link_libraries(stucanvas_heart_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_f32_video video1/f32.cpp)
    target_link_libraries(stucanvas_f32_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_f32_formula_video video1/f32_formula.cpp)
    target_link_libraries(stucanvas_f32_formula_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_f32_range_video video1/f32_range.cpp)
    target_link_libraries(stucanvas_f32_range_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_resistance_box_video video1/resistance_box.cpp)
    target_link_libraries(stucanvas_resistance_box_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_explicit_plot_video video1/explicit_plot.cpp)
    target_link_libraries(stucanvas_explicit_plot_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_marching_squares_video video1/marching_squares.cpp)
    target_link_libraries(stucanvas_marching_squares_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_interval_plot_video video1/interval_plot.cpp)
    target_link_libraries(stucanvas_interval_plot_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_de_video video1/differential_evolution.cpp)
    target_link_libraries(stucanvas_de_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_turing_machine_video video1/turing_machine.cpp)
    target_link_libraries(stucanvas_turing_machine_video PRIVATE stucanvas_backend)
    add_executable(stucanvas_brep_viz_video video1/brep_visualization.cpp)
    target_link_libraries(stucanvas_brep_viz_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_rasterization_demo_video video1/rasterization_demo.cpp)
    target_link_libraries(stucanvas_rasterization_demo_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_graphics_standards_logos_video video1/graphics_standards_logos.cpp)
    target_link_libraries(stucanvas_graphics_standards_logos_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_vpn_principle_video video1/vpn_principle_8k60.cpp)
    target_link_libraries(stucanvas_vpn_principle_video PRIVATE stucanvas_backend)
endif()
