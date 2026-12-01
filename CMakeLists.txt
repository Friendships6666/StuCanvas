cmake_minimum_required(VERSION 4.0)

set(CMAKE_LINKER_TYPE MOLD CACHE STRING "Required linker")
project(StuCanvasReborn VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES ON)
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

if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    add_compile_options(-O3 $<$<COMPILE_LANGUAGE:CXX>:-flto=full>)
    add_link_options(-fuse-ld=mold -flto=full)
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    add_compile_options(-O3 -flto=auto -fuse-linker-plugin)
    add_link_options(-fuse-ld=mold -flto=auto)
endif()

set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)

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

add_compile_options(
    -ffile-prefix-map=${CMAKE_SOURCE_DIR}=.
    -fdebug-prefix-map=${CMAKE_SOURCE_DIR}=.
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow
)

add_library(stucanvas_physics_backends STATIC
    src/physics_backends.cpp
)
target_include_directories(stucanvas_physics_backends PRIVATE
    "${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/include/nvflow"
    "${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/include/nvflowext"
)
target_compile_definitions(stucanvas_physics_backends PRIVATE
    STUCANVAS_NVFLOW_LIB_DIR="${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/_build/linux-x86_64/release"
)
target_link_libraries(stucanvas_physics_backends PRIVATE Jolt box2d ipc::toolkit ${CMAKE_DL_LIBS})

add_library(stucanvas_geometry_backends STATIC
    src/geometry_occt.cpp
    src/geometry_cgal_ops.cpp
    src/geometry_manifold_ops.cpp
    src/geometry_openvdb_ops.cpp
)
target_include_directories(stucanvas_geometry_backends PRIVATE ${OpenCASCADE_INCLUDE_DIR})
target_link_libraries(stucanvas_geometry_backends PRIVATE
    TBB::tbb CGAL::CGAL manifold::manifold OpenVDB::openvdb
    ${OpenCASCADE_FoundationClasses_LIBRARIES}
    ${OpenCASCADE_ModelingData_LIBRARIES}
    ${OpenCASCADE_ModelingAlgorithms_LIBRARIES}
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
    src/stucanvas.backend.cpp
    src/stucanvas.geometry.cpp
    src/stucanvas.art.cpp
    src/stucanvas.svgx.cpp
    src/stucanvas.graphics.cpp
    src/stucanvas.physics.cpp
    src/stucanvas.vma_impl.cpp
    src/stucanvas.stb_impl.cpp
    src/stucanvas.filament_impl.cpp
    src/stucanvas.ffmpeg_impl.cpp
)
add_dependencies(stucanvas_backend stucanvas_slang_shaders)
target_sources(stucanvas_backend
    PUBLIC
        FILE_SET CXX_MODULES
        BASE_DIRS src
        FILES
            src/stucanvas.cppm
            src/stucanvas.backend.cppm
            src/stucanvas.geometry.cppm
            src/stucanvas.art.cppm
            src/stucanvas.svgx.cppm
            src/stucanvas.graphics.cppm
            src/stucanvas.physics.cppm
)
set_source_files_properties(src/stucanvas.filament_impl.cpp PROPERTIES COMPILE_FLAGS "-fno-rtti")
set_target_properties(stucanvas_backend PROPERTIES CXX_SCAN_FOR_MODULES ON)
target_include_directories(stucanvas_backend
    PUBLIC
        ${CMAKE_SOURCE_DIR}/third_party/StuPlot/include
    PRIVATE
        ${CMAKE_SOURCE_DIR}/third_party/skia
        ${CMAKE_SOURCE_DIR}/third_party/vulkan-headers/include
        ${CMAKE_SOURCE_DIR}/third_party/vma/include
        ${CMAKE_SOURCE_DIR}/third_party/stb
        ${CMAKE_SOURCE_DIR}/third_party/filament/out/install/include
        ${CMAKE_SOURCE_DIR}/third_party/filament/libs/bluevk/include
        ${CMAKE_BINARY_DIR}/generated
)
target_compile_definitions(stucanvas_backend PRIVATE
    SK_GANESH
    SK_VULKAN
    STUCANVAS_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)

set(STUCANVAS_SKIA_OUT "${CMAKE_SOURCE_DIR}/third_party/skia/out/Release")
set(STUCANVAS_FILAMENT_LIB "${CMAKE_SOURCE_DIR}/third_party/filament/out/install/lib/x86_64")
add_library(stucanvas_imgui STATIC
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_draw.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_tables.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_widgets.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/backends/imgui_impl_sdl3.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/backends/imgui_impl_vulkan.cpp
)
target_include_directories(stucanvas_imgui
    PUBLIC
        ${CMAKE_SOURCE_DIR}/third_party/imgui
        ${CMAKE_SOURCE_DIR}/third_party/imgui/backends
        ${CMAKE_SOURCE_DIR}/third_party/vulkan-headers/include
)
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
    PRIVATE
        stucanvas_geometry_backends
        stucanvas_physics_backends
        ${STUCANVAS_FILAMENT_LIB}/libfilament.a
        ${STUCANVAS_FILAMENT_LIB}/libbackend.a
        ${STUCANVAS_FILAMENT_LIB}/libbluevk.a
        ${STUCANVAS_FILAMENT_LIB}/libfilamat.a
        ${STUCANVAS_FILAMENT_LIB}/libshaders.a
        ${STUCANVAS_FILAMENT_LIB}/libfilabridge.a
        ${STUCANVAS_FILAMENT_LIB}/libfilaflat.a
        ${STUCANVAS_FILAMENT_LIB}/libibl-lite.a
        ${STUCANVAS_FILAMENT_LIB}/libgeometry.a
        ${STUCANVAS_FILAMENT_LIB}/libutils.a
        ${STUCANVAS_FILAMENT_LIB}/libsmol-v.a
        ${STUCANVAS_FILAMENT_LIB}/libabseil.a
        ${STUCANVAS_FILAMENT_LIB}/libzstd.a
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

    add_executable(stucanvas_svg_batch_render tests/svg_batch_render.cpp)
    target_link_libraries(stucanvas_svg_batch_render PRIVATE stucanvas_backend)

    add_executable(stucanvas_cad_svg_blend_demo tests/cad_svg_blend_demo.cpp)
    target_link_libraries(stucanvas_cad_svg_blend_demo PRIVATE stucanvas_backend)

    add_executable(stucanvas_art_10_objects_demo tests/art_10_objects_demo.cpp)
    target_link_libraries(stucanvas_art_10_objects_demo PRIVATE stucanvas_backend)

    add_executable(stucanvas_video_geometry_suite_demo tests/video_geometry_suite_demo.cpp)
    target_link_libraries(stucanvas_video_geometry_suite_demo PRIVATE stucanvas_backend)

    add_executable(stucanvas_sdl3_multiwindow_demo tests/sdl3_multiwindow_demo.cpp)
    target_link_libraries(stucanvas_sdl3_multiwindow_demo PRIVATE stucanvas_backend)

    add_executable(stucanvas_sdl3_10_windows_demo tests/sdl3_10_windows_demo.cpp)
    target_link_libraries(stucanvas_sdl3_10_windows_demo PRIVATE stucanvas_backend)

    add_executable(stucanvas_pelican_bicycle_video tests/pelican_bicycle_video.cpp)
    target_link_libraries(stucanvas_pelican_bicycle_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_mc_tree_tutorial_video tests/mc_tree_tutorial_video.cpp)
    target_link_libraries(stucanvas_mc_tree_tutorial_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_flange_tutorial_video tests/flange_tutorial_video.cpp)
    target_link_libraries(stucanvas_flange_tutorial_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_steel_impact_physics_video tests/steel_impact_physics_video.cpp)
    target_link_libraries(stucanvas_steel_impact_physics_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_cycles_zerocopy_demo tests/cycles_zerocopy_demo.cpp)
    target_link_libraries(stucanvas_cycles_zerocopy_demo PRIVATE stucanvas_backend)

    add_executable(stucanvas_steel_cube_to_sphere_morph_video tests/steel_cube_to_sphere_morph_video.cpp)
    target_link_libraries(stucanvas_steel_cube_to_sphere_morph_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_extreme_world_video_demo tests/extreme_world_video_demo.cpp)
    target_link_libraries(stucanvas_extreme_world_video_demo PRIVATE stucanvas_backend)

    add_executable(stucanvas_geogebra_dag_animation_video tests/geogebra_dag_animation_video.cpp)
    target_link_libraries(stucanvas_geogebra_dag_animation_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_ssd_transistor_video tests/ssd_transistor_video.cpp)
    target_link_libraries(stucanvas_ssd_transistor_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_gear_reducer_video tests/gear_reducer_video.cpp)
    target_link_libraries(stucanvas_gear_reducer_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_scanvas_vector_preview tests/scanvas_vector_preview.cpp)
    target_link_libraries(stucanvas_scanvas_vector_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_svgx_write_preview tests/svgx_write_preview.cpp)
    target_link_libraries(stucanvas_svgx_write_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_riemann_hypothesis_video tests/riemann_hypothesis_video.cpp)
    target_link_libraries(stucanvas_riemann_hypothesis_video PRIVATE stucanvas_backend)

    add_executable(stucanvas_luisa_glass_morph_preview tests/luisa_glass_morph_preview.cpp)
    target_link_libraries(stucanvas_luisa_glass_morph_preview PRIVATE stucanvas_backend)

    add_executable(stucanvas_luisa_showcase_export tests/luisa_showcase_export.cpp)
    target_link_libraries(stucanvas_luisa_showcase_export PRIVATE stucanvas_backend)

    add_executable(stucanvas_cloth_cycles_preview tests/cloth_cycles_preview.cpp)
    target_link_libraries(stucanvas_cloth_cycles_preview PRIVATE stucanvas_backend)
endif()
