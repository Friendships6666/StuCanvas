if(TARGET stucanvas::stucanvas)
    return()
endif()

if(CMAKE_VERSION VERSION_LESS 4.0
   OR NOT CMAKE_SYSTEM_NAME STREQUAL "Linux"
   OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$"
   OR NOT CMAKE_GENERATOR MATCHES "^Ninja"
   OR NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU"
   OR CMAKE_CXX_COMPILER_VERSION VERSION_LESS 16.0)
    set(stucanvas_FOUND FALSE)
    set(stucanvas_NOT_FOUND_MESSAGE
        "The StuCanvas Linux NVIDIA SDK requires Linux x86-64, CMake 4.0+, Ninja, and GCC 16.0+ (ISO C++26 modules + -freflection).")
    return()
endif()

get_filename_component(_sc_prefix "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
set(_sc_lib "${_sc_prefix}/lib")
set(_sc_modules "${_sc_prefix}/include/stucanvas")

# Check staged compiler identity & version when provided.
include("${CMAKE_CURRENT_LIST_DIR}/stucanvasBuildInfo.cmake" OPTIONAL)
if(DEFINED STUCANVAS_SDK_COMPILER_ID
   AND NOT CMAKE_CXX_COMPILER_ID STREQUAL STUCANVAS_SDK_COMPILER_ID)
    set(stucanvas_FOUND FALSE)
    set(stucanvas_NOT_FOUND_MESSAGE
        "The SDK was built with ${STUCANVAS_SDK_COMPILER_ID}, but the consumer uses ${CMAKE_CXX_COMPILER_ID}.")
    return()
endif()
if(DEFINED STUCANVAS_SDK_COMPILER_VERSION
   AND NOT CMAKE_CXX_COMPILER_VERSION VERSION_EQUAL STUCANVAS_SDK_COMPILER_VERSION)
    set(stucanvas_FOUND FALSE)
    set(stucanvas_NOT_FOUND_MESSAGE
        "The SDK was built with ${STUCANVAS_SDK_COMPILER_ID} ${STUCANVAS_SDK_COMPILER_VERSION}, but the consumer uses ${CMAKE_CXX_COMPILER_VERSION}.")
    return()
endif()

set(_sc_module_names
    stucanvas stucanvas.algebra stucanvas.timeline stucanvas.modeling
    stucanvas.art stucanvas.svgx stucanvas.shadow stucanvas.graphics
    stucanvas.sound stucanvas.storm stucanvas.storm.bridge)
set(_sc_interfaces)
foreach(_sc_name IN LISTS _sc_module_names)
    list(APPEND _sc_interfaces "${_sc_modules}/${_sc_name}.cppm")
endforeach()

set(_sc_archives)
foreach(_sc_name IN ITEMS
    stucanvas_imgui stucanvas_modeling_kernels stucanvas_physics_solvers vortex_optix vortex_core
    Jolt box2d ipc_toolkit predicates tight_inclusion scalable_ccd spdlog TinyAD geogram_multi_precision
    skparagraph skshaper skunicode_icu skunicode_core svg skresources skia skcms wuffs
    stucanvas_backend_ffi)
    list(APPEND _sc_archives "${_sc_lib}/lib${_sc_name}.a")
endforeach()
foreach(_sc_path IN LISTS _sc_interfaces _sc_archives ITEMS
    "${_sc_lib}/libstucanvas.a"
    "${_sc_modules}/designated_init_only.h"
    "${_sc_modules}/utils/flex_vector.hpp" "${_sc_modules}/utils/pinned_vector.hpp"
    "${_sc_prefix}/include/imgui/imgui.h" "${_sc_prefix}/include/stuplot/utils/interval.hpp")
    if(NOT EXISTS "${_sc_path}")
        set(stucanvas_FOUND FALSE)
        set(stucanvas_NOT_FOUND_MESSAGE "Incomplete SDK: ${_sc_path} is missing.")
        return()
    endif()
endforeach()

include(CMakeFindDependencyMacro)
find_dependency(TBB 2023.2.0 EXACT CONFIG COMPONENTS tbb)
find_dependency(OpenCASCADE 7.9.3 EXACT CONFIG COMPONENTS FoundationClasses ModelingData ModelingAlgorithms)
find_dependency(CGAL 6.2.1 EXACT CONFIG)
find_dependency(Verdict 1.4 CONFIG)
find_dependency(manifold 3.4.1 EXACT CONFIG)
find_dependency(CUDAToolkit)
find_dependency(SDL3 CONFIG)
find_dependency(cpptrace CONFIG)
find_dependency(Boost)
find_dependency(Threads)
find_path(_sc_xxhash_include NAMES xxhash.h REQUIRED NO_CACHE)
find_program(_sc_mold NAMES mold REQUIRED NO_CACHE)

# Arch Linux supplies OpenVDB's find module rather than an OpenVDB config.
find_path(_sc_openvdb_module_dir NAMES FindOpenVDB.cmake
    PATHS ${CMAKE_SYSTEM_PREFIX_PATH} PATH_SUFFIXES lib/cmake/OpenVDB lib64/cmake/OpenVDB
    NO_CACHE)
set(_sc_saved_module_path "${CMAKE_MODULE_PATH}")
if(_sc_openvdb_module_dir)
    list(APPEND CMAKE_MODULE_PATH "${_sc_openvdb_module_dir}")
endif()
find_package(OpenVDB QUIET)
set(CMAKE_MODULE_PATH "${_sc_saved_module_path}")
if(NOT TARGET OpenVDB::openvdb)
    set(stucanvas_FOUND FALSE)
    set(stucanvas_NOT_FOUND_MESSAGE "The OpenVDB SDK dependency is missing or did not provide OpenVDB::openvdb.")
    return()
endif()

set(_sc_system_libs)
foreach(_sc_name IN ITEMS vulkan fontconfig freetype expat z zstd png16 icuuc icui18n harfbuzz jpeg
    webp webpdemux webpmux avformat avcodec swresample avutil ssl crypto)
    unset(_sc_system_lib)
    find_library(_sc_system_lib NAMES "${_sc_name}" NO_CACHE)
    if(NOT _sc_system_lib)
        set(stucanvas_FOUND FALSE)
        set(stucanvas_NOT_FOUND_MESSAGE "Missing SDK link dependency: lib${_sc_name}.")
        return()
    endif()
    list(APPEND _sc_system_libs "${_sc_system_lib}")
endforeach()

add_library(stucanvas_core_imp STATIC IMPORTED GLOBAL)
set_target_properties(stucanvas_core_imp PROPERTIES
    IMPORTED_LOCATION "${_sc_lib}/libstucanvas.a")
target_include_directories(stucanvas_core_imp INTERFACE
    "${_sc_prefix}/include" "${_sc_prefix}/include/imgui" "${_sc_xxhash_include}")
target_link_libraries(stucanvas_core_imp INTERFACE
    ${_sc_archives} TBB::tbb cpptrace::cpptrace CGAL::CGAL Verdict::verdict manifold::manifold OpenVDB::openvdb
    ${OpenCASCADE_FoundationClasses_LIBRARIES} ${OpenCASCADE_ModelingData_LIBRARIES}
    ${OpenCASCADE_ModelingAlgorithms_LIBRARIES} TKDESTEP TKXSBase
    CUDA::cudart_static CUDA::cuda_driver
    Boost::headers SDL3::SDL3 Threads::Threads ${_sc_system_libs} ${CMAKE_DL_LIBS} m)
add_library(stucanvas::core ALIAS stucanvas_core_imp)

add_library(stucanvas_cxx_modules STATIC)
target_compile_features(stucanvas_cxx_modules PUBLIC cxx_std_26)
target_compile_options(stucanvas_cxx_modules INTERFACE $<$<COMPILE_LANGUAGE:CXX>:-freflection>)
set_target_properties(stucanvas_cxx_modules PROPERTIES CXX_SCAN_FOR_MODULES ON CXX_EXTENSIONS OFF)
target_sources(stucanvas_cxx_modules PUBLIC FILE_SET CXX_MODULES
    BASE_DIRS "${_sc_modules}" FILES ${_sc_interfaces})
target_link_libraries(stucanvas_cxx_modules PUBLIC stucanvas::core)
target_link_options(stucanvas_cxx_modules INTERFACE "-fuse-ld=mold")
add_library(stucanvas::stucanvas ALIAS stucanvas_cxx_modules)
