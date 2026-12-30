cmake_minimum_required(VERSION 4.0)

set(CMAKE_LINKER_TYPE MOLD CACHE STRING "Required linker")
project(StuCanvasReborn VERSION 0.3.0 LANGUAGES C CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
    message(FATAL_ERROR "StuCanvas-Reborn exclusively targets Linux x86-64 on NVIDIA GPU platforms.")
endif()

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_SCAN_FOR_MODULES ON)
if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16.0)
    message(FATAL_ERROR
        "StuCanvas-Reborn requires GCC 16.0+ for ISO C++26 modules and P2996 static reflection (-freflection). "
        "Detected: ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}."
    )
endif()
add_compile_options($<$<AND:$<COMPILE_LANGUAGE:CXX>,$<STREQUAL:$<TARGET_PROPERTY:CXX_STANDARD>,26>>:-freflection>)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Optimized default build type" FORCE)
endif()

option(STUCANVAS_BUILD_TESTS "Build StuCanvas tests" ON)
option(STUCANVAS_BUILD_RUST_FFI "Build the Rust FFI library" ON)

find_program(MOLD_EXECUTABLE mold REQUIRED)
find_package(TBB 2023.2.0 EXACT CONFIG REQUIRED COMPONENTS tbb)
find_package(OpenCASCADE 7.9.3 EXACT CONFIG REQUIRED COMPONENTS FoundationClasses ModelingData ModelingAlgorithms)
find_package(CGAL 6.2.1 EXACT CONFIG REQUIRED)
find_package(Verdict 1.4 CONFIG REQUIRED)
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

    # Third-party IPC contact/cloth toolkit (MIT): isolated behind stucanvas_physics_solvers (PRIVATE)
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

add_library(stucanvas_physics_solvers STATIC
    src/physics_jolt.cpp
    src/physics_box2d.cpp
    src/physics_nvflow.cpp
    src/physics_ipc.cpp
    src/physics_character.cpp
    src/physics_vehicle.cpp
)
target_include_directories(stucanvas_physics_solvers SYSTEM PRIVATE
    "${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/include/nvflow"
    "${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/include/nvflowext"
)
target_compile_definitions(stucanvas_physics_solvers PRIVATE
    STUCANVAS_NVFLOW_LIB_DIR="${CMAKE_SOURCE_DIR}/third_party/nvflow/flow/_build/linux-x86_64/release"
)
if(_SC_PHYS_PREBUILT)
    target_include_directories(stucanvas_physics_solvers SYSTEM PRIVATE
        "${CMAKE_SOURCE_DIR}/third_party/jolt"
        "${CMAKE_SOURCE_DIR}/third_party/box2d/include"
        "${CMAKE_SOURCE_DIR}/third_party/ipc-toolkit/src"
        "${_SC_PREBUILT_PHYS_DIR}/include"
    )
    target_compile_options(stucanvas_physics_solvers PRIVATE -march=native)
    target_compile_definitions(stucanvas_physics_solvers PRIVATE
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
    target_link_libraries(stucanvas_physics_solvers PRIVATE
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
    target_link_libraries(stucanvas_physics_solvers PRIVATE Jolt box2d ipc::toolkit ${CMAKE_DL_LIBS})
endif()

add_library(stucanvas_modeling_kernels STATIC
    src/modeling_occt.cpp
    src/modeling_cgal.cpp
    src/modeling_cgal_recon.cpp
    src/modeling_cgal_uv_ops.cpp
    src/modeling_cgal_point_cloud.cpp
    src/modeling_manifold.cpp
    src/modeling_openvdb.cpp
    src/modeling_sculpt.cpp
    src/modeling_sculpt_modern.cpp
    src/modeling_tetmesh.cpp
    src/modeling_fea_geometry.cpp
)
target_include_directories(stucanvas_modeling_kernels PRIVATE ${OpenCASCADE_INCLUDE_DIR} /usr/include/eigen3)
target_compile_definitions(stucanvas_modeling_kernels PRIVATE CGAL_EIGEN3_ENABLED)
target_link_libraries(stucanvas_modeling_kernels PRIVATE
    TBB::tbb CGAL::CGAL Verdict::verdict manifold::manifold OpenVDB::openvdb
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

stucanvas_add_slang_stage("src/shaders/vector_sdf_points.slang" vertex vertexMain vector_sdf_points_vert kVectorSdfPointsVertSpirv)
stucanvas_add_slang_stage("src/shaders/vector_sdf_points.slang" fragment fragmentMain vector_sdf_points_frag kVectorSdfPointsFragSpirv)
stucanvas_add_slang_stage("src/shaders/vector_sdf_lines.slang" vertex vertexMain vector_sdf_lines_vert kVectorSdfLinesVertSpirv)
stucanvas_add_slang_stage("src/shaders/vector_sdf_lines.slang" fragment fragmentMain vector_sdf_lines_frag kVectorSdfLinesFragSpirv)
stucanvas_add_slang_stage("src/shaders/vector_mesh.slang" vertex vertexMain vector_mesh_vert kVectorMeshVertSpirv)
stucanvas_add_slang_stage("src/shaders/vector_mesh.slang" fragment fragmentMain vector_mesh_frag kVectorMeshFragSpirv)
stucanvas_add_slang_stage("src/shaders/vector_path_sample.slang" compute computeMain vector_path_sample kVectorPathSampleSpirv)
set(VORTEX_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(VORTEX_ENABLE_OPTIX ON CACHE BOOL "" FORCE)
set(VORTEX_REQUIRE_OPTIX ON CACHE BOOL "" FORCE)
add_subdirectory(third_party/vortex EXCLUDE_FROM_ALL)

stucanvas_add_slang_stage("src/shaders/vector_path_fill.slang" vertex vertexMain vector_path_fill_vert kVectorPathFillVertSpirv)
stucanvas_add_slang_stage("src/shaders/vector_path_fill.slang" fragment fragmentMain vector_path_fill_frag kVectorPathFillFragSpirv)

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

add_library(stucanvas
    src/stucanvas.algebra.cpp
    src/stucanvas.timeline.cpp
    src/stucanvas.modeling.cpp
    src/stucanvas.modeling.mesh.cpp
    src/stucanvas.modeling.brep.cpp
    src/stucanvas.modeling.volume.cpp
    src/stucanvas.modeling.group.cpp
    src/stucanvas.modeling.point_cloud.cpp
    src/stucanvas.modeling.svgx.cpp
    src/stucanvas.modeling.vector_path.cpp
    src/stucanvas.vortex.fbip.cpp
    src/stucanvas.vector.fbip.cpp
    src/stucanvas.vector.charts.cpp
    src/stucanvas.vector.primitives.cpp
    src/stucanvas.svgx.fbip.cpp
    src/stucanvas.render_object.cpp
    src/stucanvas.art.cpp
    src/stucanvas.svgx.cpp
    src/stucanvas.shadow.cpp
    src/stucanvas.shadow.art.cpp
    src/stucanvas.shadow.viz.cpp
    src/stucanvas.shadow.text.cpp
    src/stucanvas.shadow.layout.cpp
    src/stucanvas.shadow.svgx.cpp
    src/stucanvas.graphics.cpp
    src/stucanvas.graphics.skia.cpp
    src/stucanvas.graphics.io.cpp
    src/stucanvas.graphics.vector.cpp
    src/stucanvas.graphics.vortex.cpp
    src/stucanvas.graphics.execute.cpp
    src/stucanvas.graphics.postprocess.cpp
    src/stucanvas.sound.cpp
    src/stucanvas.storm.cpp
    src/stucanvas.storm.scene3d.cpp
    src/stucanvas.storm.scene2d.cpp
    src/stucanvas.storm.fluid.cpp
    src/stucanvas.storm.chrono.cpp
    src/stucanvas.storm.openlb.cpp
    src/stucanvas.storm.openfoam.cpp
    src/stucanvas.storm.liquid.cpp
    src/stucanvas.storm.character.cpp
    src/stucanvas.storm.vehicle.cpp
    src/stucanvas.storm.fea.cpp
    src/stucanvas.storm.bridge.cpp
    src/graphics_vma.cpp
    src/graphics_stb.cpp
    src/graphics_ffmpeg.cpp
)
add_dependencies(stucanvas stucanvas_slang_shaders)
target_sources(stucanvas
    PUBLIC
        FILE_SET CXX_MODULES
        BASE_DIRS src
        FILES
            src/stucanvas.cppm
            src/stucanvas.algebra.cppm
            src/stucanvas.timeline.cppm
            src/stucanvas.modeling.cppm
            src/stucanvas.art.cppm
            src/stucanvas.svgx.cppm
            src/stucanvas.shadow.cppm
            src/stucanvas.graphics.cppm
            src/stucanvas.sound.cppm
            src/stucanvas.storm.cppm
            src/stucanvas.storm.bridge.cppm
)
set_source_files_properties(src/graphics_stb.cpp src/graphics_vma.cpp PROPERTIES COMPILE_FLAGS "-w")
set_target_properties(stucanvas PROPERTIES CXX_SCAN_FOR_MODULES ON)
target_include_directories(stucanvas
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
target_compile_definitions(stucanvas PRIVATE
    SK_GANESH
    SK_VULKAN
    STUCANVAS_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    STUCANVAS_PHYSICS_PLUGIN_DIR="${CMAKE_BINARY_DIR}/physics_plugins"
    STUCANVAS_OPENFOAM_PREFIX="${CMAKE_SOURCE_DIR}/third_party/physics_deps/foam/usr"
    STUCANVAS_CALCULIX_PREFIX="${CMAKE_SOURCE_DIR}/third_party/physics_deps/calculix/usr"
)

# Symbol-isolated RTLD_LOCAL C-ABI plugins for Chrono & OpenLB (zero Eigen/tinyxml2 ABI overlap).
set(STUCANVAS_PHYSICS_DEPS "${CMAKE_SOURCE_DIR}/third_party/physics_deps" CACHE PATH "Local physics installation")
if(EXISTS "${STUCANVAS_PHYSICS_DEPS}/install/lib/libChrono_core.so")
    find_package(Eigen3 QUIET)
    if(Eigen3_FOUND)
        add_library(stucanvas_chrono_plugin MODULE src/plugins/chrono_plugin.cpp)
        set_target_properties(stucanvas_chrono_plugin PROPERTIES
            CXX_STANDARD 20
            CXX_SCAN_FOR_MODULES OFF
            LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/physics_plugins"
            BUILD_RPATH "${STUCANVAS_PHYSICS_DEPS}/install/lib"
        )
        target_include_directories(stucanvas_chrono_plugin SYSTEM PRIVATE "${STUCANVAS_PHYSICS_DEPS}/install/include")
        target_compile_options(stucanvas_chrono_plugin PRIVATE -march=native -fvisibility=hidden -fvisibility-inlines-hidden)
        target_link_options(stucanvas_chrono_plugin PRIVATE -Wl,--exclude-libs,ALL -Wl,--version-script=${CMAKE_SOURCE_DIR}/src/plugins/plugin_exports.lds)
        target_link_libraries(stucanvas_chrono_plugin PRIVATE "${STUCANVAS_PHYSICS_DEPS}/install/lib/libChrono_core.so" Eigen3::Eigen)
        add_dependencies(stucanvas stucanvas_chrono_plugin)
    endif()
endif()
if(EXISTS "${STUCANVAS_PHYSICS_DEPS}/olb-1.9r0/build/lib/libolbcore.a")
    add_library(stucanvas_olb_plugin MODULE src/plugins/openlb_plugin.cpp)
    set_target_properties(stucanvas_olb_plugin PROPERTIES
        CXX_STANDARD 20
        CXX_SCAN_FOR_MODULES OFF
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/physics_plugins"
    )
    target_include_directories(stucanvas_olb_plugin SYSTEM PRIVATE
        "${STUCANVAS_PHYSICS_DEPS}/olb-1.9r0/src"
        "${STUCANVAS_PHYSICS_DEPS}/olb-1.9r0/external/tinyxml2"
    )
    target_compile_definitions(stucanvas_olb_plugin PRIVATE
        PLATFORM_CPU_SISD
        DEFAULT_FLOATING_POINT_TYPE=double
        OLB_VERSION="1.9r0"
    )
    target_compile_options(stucanvas_olb_plugin PRIVATE -fvisibility=hidden -fvisibility-inlines-hidden)
    target_link_options(stucanvas_olb_plugin PRIVATE -Wl,--exclude-libs,ALL -Wl,--version-script=${CMAKE_SOURCE_DIR}/src/plugins/plugin_exports.lds)
    target_link_libraries(stucanvas_olb_plugin PRIVATE
        "${STUCANVAS_PHYSICS_DEPS}/olb-1.9r0/build/lib/libolbcore.a"
        "${STUCANVAS_PHYSICS_DEPS}/olb-1.9r0/external/lib/libtinyxml2.a"
        z
    )
    add_dependencies(stucanvas stucanvas_olb_plugin)
endif()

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

target_link_libraries(stucanvas
    PUBLIC
        TBB::tbb
        cpptrace::cpptrace
        stucanvas_imgui
        vortex::vortex
    PRIVATE
        stucanvas_modeling_kernels
        stucanvas_physics_solvers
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
        zstd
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
    add_dependencies(stucanvas stucanvas_rust_ffi)
    target_link_libraries(stucanvas PRIVATE ${STUCANVAS_RUST_FFI_LIB} ssl crypto dl pthread m)
endif()

if(STUCANVAS_BUILD_TESTS)
    enable_testing()
    add_executable(stucanvas_integration_tests tests/integration_tests.cpp)
    target_compile_options(stucanvas_integration_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_integration_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.integration COMMAND stucanvas_integration_tests)

    add_executable(stucanvas_modeling_tests tests/modeling_tests.cpp)
    target_compile_options(stucanvas_modeling_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_modeling_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.modeling COMMAND stucanvas_modeling_tests)

    add_executable(stucanvas_modeling_stress_tests tests/modeling_stress_tests.cpp)
    target_compile_options(stucanvas_modeling_stress_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_modeling_stress_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.modeling_stress COMMAND stucanvas_modeling_stress_tests)

    add_executable(stucanvas_ai_modeling_tests tests/ai_modeling.cpp)
    target_compile_options(stucanvas_ai_modeling_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_ai_modeling_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.ai_modeling COMMAND stucanvas_ai_modeling_tests)
    add_test(NAME stucanvas.ai_api COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ai_api.py)
    set(ai_examples "${CMAKE_CURRENT_BINARY_DIR}/ai_examples.cpp")
    add_custom_command(OUTPUT "${ai_examples}"
        COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/tests/ai_recipes.py "${ai_examples}"
        DEPENDS ai_api.py api/api.json tests/ai_recipes.py VERBATIM)
    add_library(stucanvas_ai_examples OBJECT "${ai_examples}")
    target_link_libraries(stucanvas_ai_examples PRIVATE stucanvas)
    add_dependencies(stucanvas_ai_modeling_tests stucanvas_ai_examples)

    add_executable(stucanvas_designated_init_tests tests/designated_init_tests.cpp)
    target_link_libraries(stucanvas_designated_init_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.designated_init COMMAND stucanvas_designated_init_tests)

    add_executable(stucanvas_shadow_tests tests/shadow_tests.cpp)
    target_compile_options(stucanvas_shadow_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_shadow_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.shadow COMMAND stucanvas_shadow_tests)

    add_executable(stucanvas_shadow_stress_tests tests/shadow_stress_tests.cpp)
    target_compile_options(stucanvas_shadow_stress_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_shadow_stress_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.shadow_stress COMMAND stucanvas_shadow_stress_tests)

    add_executable(stucanvas_graphics_pool_stress tests/graphics_pool_stress.cpp)
    target_compile_options(stucanvas_graphics_pool_stress PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_graphics_pool_stress PRIVATE stucanvas)
    add_test(NAME stucanvas.graphics_pool_stress COMMAND stucanvas_graphics_pool_stress)

    add_executable(stucanvas_svgx_write_preview tests/svgx_write_preview.cpp)
    target_link_libraries(stucanvas_svgx_write_preview PRIVATE stucanvas)

    add_executable(stucanvas_svgx_js_code_video tests/svgx_js_code_video.cpp)
    target_link_libraries(stucanvas_svgx_js_code_video PRIVATE stucanvas)

    add_executable(stucanvas_typst_implicit_morph_warp_video tests/typst_implicit_morph_warp_video.cpp)
    target_link_libraries(stucanvas_typst_implicit_morph_warp_video PRIVATE stucanvas)

    add_executable(stucanvas_riemann_hypothesis_video tests/riemann_hypothesis_video.cpp)
    target_link_libraries(stucanvas_riemann_hypothesis_video PRIVATE stucanvas)

    add_executable(stucanvas_artistic_sculpt_preview tests/artistic_sculpt_preview.cpp)
    target_link_libraries(stucanvas_artistic_sculpt_preview PRIVATE stucanvas)

    add_executable(stucanvas_crane_clay_preview tests/crane_clay_preview.cpp)
    target_link_libraries(stucanvas_crane_clay_preview PRIVATE stucanvas)

    add_executable(stucanvas_ai_news_video tests/ai_news_video.cpp)
    target_link_libraries(stucanvas_ai_news_video PRIVATE stucanvas)

    add_executable(stucanvas_ref_recreation_video tests/ref_recreation_video.cpp)
    target_link_libraries(stucanvas_ref_recreation_video PRIVATE stucanvas)

    add_executable(stucanvas_sound_sync_2d_video tests/sound_sync_2d_video.cpp)
    target_link_libraries(stucanvas_sound_sync_2d_video PRIVATE stucanvas)

    add_executable(stucanvas_ed25519_video tests/ed25519_video.cpp)
    target_link_libraries(stucanvas_ed25519_video PRIVATE stucanvas)

    add_executable(stucanvas_vortex_astrolabe_preview tests/vortex_astrolabe_preview.cpp)
    target_link_libraries(stucanvas_vortex_astrolabe_preview PRIVATE stucanvas)

    add_executable(stucanvas_vortex_drill_preview tests/vortex_drill_preview.cpp)
    target_link_libraries(stucanvas_vortex_drill_preview PRIVATE stucanvas)

    add_executable(stucanvas_vortex_bushing_preview tests/vortex_bushing_preview.cpp)
    target_link_libraries(stucanvas_vortex_bushing_preview PRIVATE stucanvas)

    add_executable(stucanvas_vortex_pumpjack_preview tests/vortex_pumpjack_preview.cpp)
    target_link_libraries(stucanvas_vortex_pumpjack_preview PRIVATE stucanvas)

    add_executable(stucanvas_vortex_earth_preview tests/vortex_earth_preview.cpp)
    target_include_directories(stucanvas_vortex_earth_preview PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
    target_link_libraries(stucanvas_vortex_earth_preview PRIVATE stucanvas)

    add_executable(stucanvas_vortex_smart_uv_test tests/vortex_smart_uv_test.cpp)
    target_link_libraries(stucanvas_vortex_smart_uv_test PRIVATE stucanvas)

    add_executable(stucanvas_vortex_earth_xian_la_video tests/vortex_earth_xian_la_video.cpp)
    target_include_directories(stucanvas_vortex_earth_xian_la_video PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
    target_link_libraries(stucanvas_vortex_earth_xian_la_video PRIVATE stucanvas)

    add_executable(stucanvas_vortex_volume_benchmark tests/vortex_volume_benchmark.cpp)
    target_link_libraries(stucanvas_vortex_volume_benchmark PRIVATE stucanvas)

    add_executable(stucanvas_vortex_volume_matrix tests/vortex_volume_matrix.cpp)
    target_link_libraries(stucanvas_vortex_volume_matrix PRIVATE stucanvas)

    add_executable(stucanvas_vortex_dlss_benchmark tests/vortex_dlss_benchmark.cpp)
    target_link_libraries(stucanvas_vortex_dlss_benchmark PRIVATE stucanvas)

    add_executable(stucanvas_vortex_v8_engine_benchmark tests/vortex_v8_engine_benchmark.cpp)
    target_link_libraries(stucanvas_vortex_v8_engine_benchmark PRIVATE stucanvas)
    add_executable(stucanvas_cloth_tests tests/cloth_contact.cpp)
    target_compile_options(stucanvas_cloth_tests PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_cloth_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.cloth COMMAND stucanvas_cloth_tests)

    add_executable(stucanvas_storm_invariants tests/storm_invariants.cpp)
    target_compile_options(stucanvas_storm_invariants PRIVATE -UNDEBUG)
    target_link_libraries(stucanvas_storm_invariants PRIVATE stucanvas)
    add_test(NAME stucanvas.storm_invariants COMMAND stucanvas_storm_invariants)

    add_executable(stucanvas_reflect_hash_tests tests/reflect_hash_tests.cpp)
    target_compile_options(stucanvas_reflect_hash_tests PRIVATE -UNDEBUG)
    target_include_directories(stucanvas_reflect_hash_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(stucanvas_reflect_hash_tests PRIVATE stucanvas)
    add_test(NAME stucanvas.reflect_hash COMMAND stucanvas_reflect_hash_tests)

    add_executable(stucanvas_api_reflect tools/api_reflect.cpp)
    target_compile_options(stucanvas_api_reflect PRIVATE -fconstexpr-ops-limit=200000000 -fconstexpr-loop-limit=2000000)
    target_link_libraries(stucanvas_api_reflect PRIVATE stucanvas)
    add_custom_target(stucanvas_api_index
        COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_SOURCE_DIR}/api
        COMMAND $<TARGET_FILE:stucanvas_api_reflect> ${CMAKE_CURRENT_SOURCE_DIR}/api/api.generated.json
        COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/ai_index.py --root ${CMAKE_CURRENT_SOURCE_DIR}
        DEPENDS stucanvas_api_reflect
        COMMENT "Generating C++26 reflected API index (api/api.generated.json -> api/api.json)"
    )
    add_custom_target(stucanvas_api_semantic_index
        COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/ai_api.py semantic --build
        DEPENDS stucanvas_api_index
        COMMENT "Building GPU semantic vector database (api/api.json -> api/api.semantic.db)"
    )
    option(STUCANVAS_MULTIPHYSICS "Run the six-backend physics slice" OFF)
    if(STUCANVAS_MULTIPHYSICS)
        add_subdirectory(tests/multiphysics)
    endif()

    add_executable(stucanvas_flag EXCLUDE_FROM_ALL tests/flag.cpp)
    target_link_libraries(stucanvas_flag PRIVATE stucanvas)
    add_executable(stucanvas_lilac EXCLUDE_FROM_ALL tests/lilac.cpp)
    target_link_libraries(stucanvas_lilac PRIVATE stucanvas)
    add_executable(stucanvas_v8studio EXCLUDE_FROM_ALL tests/v8studio.cpp)
    target_link_libraries(stucanvas_v8studio PRIVATE stucanvas)
    add_executable(stucanvas_moment_of_inertia_video EXCLUDE_FROM_ALL tests/moment_of_inertia_video.cpp)
    target_link_libraries(stucanvas_moment_of_inertia_video PRIVATE stucanvas)
    add_executable(stucanvas_storm_fea_video EXCLUDE_FROM_ALL tests/storm_fea_video.cpp)
    target_link_libraries(stucanvas_storm_fea_video PRIVATE stucanvas)
    add_executable(stucanvas_aquarium_piston_vortex EXCLUDE_FROM_ALL tests/aquarium_piston_vortex.cpp)
    target_link_libraries(stucanvas_aquarium_piston_vortex PRIVATE stucanvas)

    find_library(STUCANVAS_CAIRO_LIBRARY cairo)
    find_path(STUCANVAS_CAIRO_INCLUDE_DIR cairo/cairo.h)
    if(STUCANVAS_CAIRO_LIBRARY AND STUCANVAS_CAIRO_INCLUDE_DIR)
        add_executable(stucanvas_shanghai EXCLUDE_FROM_ALL tests/shanghai.cpp)
        target_include_directories(stucanvas_shanghai PRIVATE ${STUCANVAS_CAIRO_INCLUDE_DIR})
        target_link_libraries(stucanvas_shanghai PRIVATE stucanvas ${STUCANVAS_CAIRO_LIBRARY})
    endif()

    add_executable(stucanvas_vortex_gltf_render third_party/vortex/tests/gltf_render_cli.cpp)
    target_include_directories(stucanvas_vortex_gltf_render PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
    target_link_libraries(stucanvas_vortex_gltf_render PRIVATE vortex::vortex)
endif()

option(STUCANVAS_BUILD_VIDEO1 "Build the video1 production renderer" OFF)
if(STUCANVAS_BUILD_VIDEO1)
    add_executable(stucanvas_heart_video video1/heart.cpp)
    target_link_libraries(stucanvas_heart_video PRIVATE stucanvas)
    add_executable(stucanvas_f32_video video1/f32.cpp)
    target_link_libraries(stucanvas_f32_video PRIVATE stucanvas)
    add_executable(stucanvas_f32_formula_video video1/f32_formula.cpp)
    target_link_libraries(stucanvas_f32_formula_video PRIVATE stucanvas)
    add_executable(stucanvas_f32_range_video video1/f32_range.cpp)
    target_link_libraries(stucanvas_f32_range_video PRIVATE stucanvas)
    add_executable(stucanvas_resistance_box_video video1/resistance_box.cpp)
    target_link_libraries(stucanvas_resistance_box_video PRIVATE stucanvas)
    add_executable(stucanvas_explicit_plot_video video1/explicit_plot.cpp)
    target_link_libraries(stucanvas_explicit_plot_video PRIVATE stucanvas)
    add_executable(stucanvas_marching_squares_video video1/marching_squares.cpp)
    target_link_libraries(stucanvas_marching_squares_video PRIVATE stucanvas)
    add_executable(stucanvas_interval_plot_video video1/interval_plot.cpp)
    target_link_libraries(stucanvas_interval_plot_video PRIVATE stucanvas)
    add_executable(stucanvas_de_video video1/differential_evolution.cpp)
    target_link_libraries(stucanvas_de_video PRIVATE stucanvas)
    add_executable(stucanvas_turing_machine_video video1/turing_machine.cpp)
    target_link_libraries(stucanvas_turing_machine_video PRIVATE stucanvas)
    add_executable(stucanvas_brep_viz_video video1/brep_visualization.cpp)
    target_link_libraries(stucanvas_brep_viz_video PRIVATE stucanvas)

    add_executable(stucanvas_rasterization_demo_video video1/rasterization_demo.cpp)
    target_link_libraries(stucanvas_rasterization_demo_video PRIVATE stucanvas)

    add_executable(stucanvas_graphics_standards_logos_video video1/graphics_standards_logos.cpp)
    target_link_libraries(stucanvas_graphics_standards_logos_video PRIVATE stucanvas)

    add_executable(stucanvas_vpn_principle_video video1/vpn_principle_8k60.cpp)
    target_link_libraries(stucanvas_vpn_principle_video PRIVATE stucanvas)

    add_executable(stucanvas_icmp_protocol_video video1/icmp_protocol_8k60.cpp)
    target_link_libraries(stucanvas_icmp_protocol_video PRIVATE stucanvas)

    add_executable(stucanvas_icmp_earth_video video1/icmp_earth_cn_us.cpp)
    target_include_directories(stucanvas_icmp_earth_video PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/stb)
    target_compile_definitions(stucanvas_icmp_earth_video PRIVATE STUCANVAS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(stucanvas_icmp_earth_video PRIVATE stucanvas)
endif()
