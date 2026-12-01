cmake_minimum_required(VERSION 3.28)

if(NOT TARGET stucanvas::backend)
    find_package(TBB CONFIG REQUIRED COMPONENTS tbb)
    find_package(OpenCASCADE CONFIG REQUIRED COMPONENTS FoundationClasses ModelingData ModelingAlgorithms)
    find_package(CGAL CONFIG REQUIRED)
    find_package(manifold CONFIG REQUIRED)
    find_package(SDL3 REQUIRED)
    find_package(cpptrace CONFIG REQUIRED)

    set(_SC_ROOT "/opt/stucanvas")
    set(_SC_LIB "${_SC_ROOT}/lib")

    add_library(stucanvas_backend_imp STATIC IMPORTED GLOBAL)
    set_target_properties(stucanvas_backend_imp PROPERTIES
        IMPORTED_LOCATION "${_SC_LIB}/libstucanvas_backend.a"
        INTERFACE_INCLUDE_DIRECTORIES "${_SC_ROOT}/include/imgui"
        INTERFACE_LINK_LIBRARIES "TBB::tbb;cpptrace::cpptrace;${_SC_LIB}/libstucanvas_imgui.a;${_SC_LIB}/libstucanvas_geometry_backends.a;${_SC_LIB}/libstucanvas_physics_backends.a;${_SC_LIB}/libJolt.a;${_SC_LIB}/libbox2d.a;${_SC_LIB}/libstucanvas_backend_ffi.a;${_SC_LIB}/libfilament.a;${_SC_LIB}/libbackend.a;${_SC_LIB}/libbluevk.a;${_SC_LIB}/libfilamat.a;${_SC_LIB}/libshaders.a;${_SC_LIB}/libfilabridge.a;${_SC_LIB}/libfilaflat.a;${_SC_LIB}/libibl-lite.a;${_SC_LIB}/libgeometry.a;${_SC_LIB}/libutils.a;${_SC_LIB}/libsmol-v.a;${_SC_LIB}/libabseil.a;${_SC_LIB}/libzstd.a;${_SC_LIB}/libskparagraph.a;${_SC_LIB}/libskshaper.a;${_SC_LIB}/libskunicode_icu.a;${_SC_LIB}/libskunicode_core.a;${_SC_LIB}/libsvg.a;${_SC_LIB}/libskresources.a;${_SC_LIB}/libskia.a;${_SC_LIB}/libskcms.a;${_SC_LIB}/libwuffs.a;CGAL::CGAL;manifold::manifold;${OpenCASCADE_FoundationClasses_LIBRARIES};${OpenCASCADE_ModelingData_LIBRARIES};${OpenCASCADE_ModelingAlgorithms_LIBRARIES};SDL3::SDL3;vulkan;fontconfig;freetype;expat;z;png16;icuuc;icui18n;harfbuzz;jpeg;webp;webpdemux;webpmux;avformat;avcodec;avutil;ssl;crypto;dl;pthread;m"
    )
    add_library(stucanvas::backend ALIAS stucanvas_backend_imp)
endif()

if(NOT TARGET stucanvas::stucanvas)
    add_library(stucanvas_cxx_modules STATIC)
    target_compile_features(stucanvas_cxx_modules PUBLIC cxx_std_23)
    set_target_properties(stucanvas_cxx_modules PROPERTIES CXX_SCAN_FOR_MODULES ON)
    target_sources(stucanvas_cxx_modules
        PUBLIC
            FILE_SET CXX_MODULES
            BASE_DIRS "/opt/stucanvas/include/stucanvas"
            FILES
                "/opt/stucanvas/include/stucanvas/stucanvas.cppm"
                "/opt/stucanvas/include/stucanvas/stucanvas.backend.cppm"
                "/opt/stucanvas/include/stucanvas/stucanvas.geometry.cppm"
                "/opt/stucanvas/include/stucanvas/stucanvas.art.cppm"
                "/opt/stucanvas/include/stucanvas/stucanvas.svgx.cppm"
                "/opt/stucanvas/include/stucanvas/stucanvas.graphics.cppm"
                "/opt/stucanvas/include/stucanvas/stucanvas.physics.cppm"
    )
    target_link_libraries(stucanvas_cxx_modules PUBLIC stucanvas::backend)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        target_compile_options(stucanvas_cxx_modules PRIVATE -O3 -flto=full)
        target_link_options(stucanvas_cxx_modules INTERFACE -fuse-ld=mold -flto=full)
    endif()
    add_library(stucanvas::stucanvas ALIAS stucanvas_cxx_modules)
endif()
