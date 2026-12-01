#!/usr/bin/env bash
set -euo pipefail

# Bootstrap all third-party dependencies at pinned commits so a fresh GitHub clone
# of StuCanvas can build the full C++23 module library, Cycles worker, and OCI SDK.
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TP_DIR="${ROOT_DIR}/third_party"
mkdir -p "${TP_DIR}"

clone_pinned() {
    local dir="$1"
    local url="$2"
    local rev="$3"
    if [[ -d "${dir}/.git" ]]; then
        echo "[skip] ${dir} already exists"
        return 0
    fi
    echo "[clone] ${url} @ ${rev} -> ${dir}"
    mkdir -p "${dir}"
    git -C "${dir}" init -q
    git -C "${dir}" remote add origin "${url}"
    git -C "${dir}" fetch --depth 1 origin "${rev}"
    git -C "${dir}" checkout -q FETCH_HEAD
}

echo "=== 1. Fetching pinned third_party repositories ==="
clone_pinned "${TP_DIR}/vulkan-headers" "https://github.com/KhronosGroup/Vulkan-Headers.git" "d277a0a"
clone_pinned "${TP_DIR}/vma"            "https://github.com/GPUOpen-LibrariesAndSDKs/VulkanMemoryAllocator.git" "0f1a757"
clone_pinned "${TP_DIR}/stb"            "https://github.com/nothings/stb.git" "6b5799b"
clone_pinned "${TP_DIR}/jolt"           "https://github.com/jrouwe/JoltPhysics.git" "7c06cfc"
clone_pinned "${TP_DIR}/box2d"          "https://github.com/erincatto/box2d.git" "a394b5b"
clone_pinned "${TP_DIR}/optix-dev"      "https://github.com/NVIDIA/optix-dev.git" "f1f6dd8"
clone_pinned "${TP_DIR}/skia"           "https://skia.googlesource.com/skia.git" "0448936"
clone_pinned "${TP_DIR}/filament"       "https://github.com/google/filament.git" "863e7d72"
clone_pinned "${TP_DIR}/cycles"         "https://github.com/blender/cycles.git" "6ea3d9b"
clone_pinned "${TP_DIR}/imgui"          "https://github.com/ocornut/imgui.git" "c84ec1e"

echo "=== 2. Fetching Slang compiler (v2026.23) ==="
if [[ ! -x "${TP_DIR}/slang/bin/slangc" ]]; then
    mkdir -p "${TP_DIR}/slang"
    curl -fsSL "https://github.com/shader-slang/slang/releases/download/v2026.23/slang-2026.23-linux-x86_64.tar.gz" \
        | tar -xz -C "${TP_DIR}/slang"
fi

echo "=== 3. Fetching locked Rust crates for offline FFI build ==="
cargo fetch --locked --manifest-path "${ROOT_DIR}/rust/ffi_backend/Cargo.toml"

echo "=== 4. Building Skia (Ganesh + Vulkan + SkParagraph/SVG) ==="
if [[ ! -f "${TP_DIR}/skia/out/Release/libskia.a" ]]; then
    (
        cd "${TP_DIR}/skia"
        python3 tools/git-sync-deps
        bin/gn gen out/Release --args='is_official_build=true is_debug=false skia_use_vulkan=true skia_use_gl=false skia_use_system_expat=true skia_use_system_icu=true skia_use_system_libjpeg_turbo=true skia_use_system_libpng=true skia_use_system_libwebp=true skia_use_system_zlib=true skia_use_system_harfbuzz=true skia_use_system_freetype2=true skia_enable_svg=true skia_enable_skparagraph=true skia_enable_skshaper=true cc="clang" cxx="clang++"'
        ninja -C out/Release skia skparagraph skshaper svg skresources skcms wuffs skunicode_core skunicode_icu
    )
fi

echo "=== 5. Building Filament (Vulkan release install) ==="
if [[ ! -f "${TP_DIR}/filament/out/install/lib/x86_64/libfilament.a" ]]; then
    (
        cd "${TP_DIR}/filament"
        CC=clang CXX=clang++ ./build.sh -p desktop -i -W release
    )
fi

echo "=== 6. Patching & building Cycles worker + CUDA/OptiX kernels ==="
CYCLES_APP_CMAKE="${TP_DIR}/cycles/src/app/CMakeLists.txt"
if ! grep -q "stucanvas_cycles_worker" "${CYCLES_APP_CMAKE}"; then
    python3 - "${CYCLES_APP_CMAKE}" <<'PY'
import sys
from pathlib import Path

p = Path(sys.argv[1])
txt = p.read_text()
needle = "  target_link_libraries(cycles PRIVATE ${LIB})"
snippet = """  target_link_libraries(cycles PRIVATE ${LIB})

  set(_sc_worker_src "${CMAKE_SOURCE_DIR}/../../src/cycles_worker_main.cpp")
  if(EXISTS "${_sc_worker_src}")
    add_executable(stucanvas_cycles_worker "${_sc_worker_src}")
    target_include_directories(stucanvas_cycles_worker PRIVATE "${CMAKE_SOURCE_DIR}/../../src")
    target_link_libraries(stucanvas_cycles_worker PRIVATE ${LIB})
    if(UNIX AND NOT APPLE)
      target_link_options(stucanvas_cycles_worker PRIVATE
        -Wl,--exclude-libs,libextern_cuew.a
        -Wl,--disable-new-dtags
        "-Wl,-rpath,${CMAKE_SOURCE_DIR}/lib/linux_x64/openjph/lib")
      set_property(TARGET stucanvas_cycles_worker APPEND PROPERTY BUILD_RPATH
        "${CMAKE_SOURCE_DIR}/lib/linux_x64/openjph/lib"
        "${CMAKE_SOURCE_DIR}/lib/linux_x64/openimagedenoise/lib"
        "${CMAKE_SOURCE_DIR}/lib/linux_x64/tbb/lib"
      )
    endif()
  endif()"""
assert needle in txt, "Expected target_link_libraries(cycles ...) anchor not found"
p.write_text(txt.replace(needle, snippet, 1))
PY
fi

if [[ ! -x "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]]; then
    if [[ ! -d "${TP_DIR}/cycles/lib/linux_x64" ]]; then
        (cd "${TP_DIR}/cycles" && ./src/cmake/make_update.py || true)
    fi
    cmake -S "${TP_DIR}/cycles" -B "${TP_DIR}/cycles/build" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DWITH_CYCLES_STANDALONE=ON \
        -DWITH_CYCLES_STANDALONE_GUI=OFF \
        -DWITH_CYCLES_DEVICE_CUDA=ON \
        -DWITH_CYCLES_CUDA_BINARIES=ON \
        -DCYCLES_CUDA_BINARIES_ARCH="compute_75;sm_75;sm_86;sm_89;sm_120" \
        -DWITH_CYCLES_DEVICE_OPTIX=ON \
        -DOPTIX_ROOT_DIR="${TP_DIR}/optix-dev" \
        -DWITH_CYCLES_OSL=ON \
        -DWITH_CYCLES_OPENVDB=ON \
        -DWITH_CYCLES_OPENIMAGEDENOISE=ON \
        -DWITH_CYCLES_EMBREE=ON
    cmake --build "${TP_DIR}/cycles/build" \
        --target stucanvas_cycles_worker cycles_kernel_cuda cycles_kernel_optix \
        -j"$(nproc)"
    mkdir -p "${TP_DIR}/cycles/build/bin/lib"
    find "${TP_DIR}/cycles/build/src/kernel/device" -name "*.zst" -exec ln -sf {} "${TP_DIR}/cycles/build/bin/lib/" \;
    ln -sf ../../openjph/lib/libopenjph.so.0.25 "${TP_DIR}/cycles/lib/linux_x64/openimageio/lib/libopenjph.so.0.25" 2>/dev/null || true
fi

echo "=== 7. Fetching & building LuisaRender (Vulkan backend + in-process C-ABI bridge) ==="
if [[ ! -d "${TP_DIR}/LuisaRender/.git" ]]; then
    git clone --depth 1 --recursive https://github.com/LuisaGroup/LuisaRender.git "${TP_DIR}/LuisaRender"
fi
if [[ ! -f "${TP_DIR}/luisa_vk_sdk/libdxcompiler.so" ]]; then
    mkdir -p "${TP_DIR}/luisa_vk_sdk"
    curl -fsSL -o /tmp/luisa_linux_dxc.zip \
        "https://github.com/LuisaGroup/SDKs/releases/download/sdk/linux_dxc_20261119_x86_64.zip"
    unzip -q -o /tmp/luisa_linux_dxc.zip -d "${TP_DIR}/luisa_vk_sdk"
    rm -f /tmp/luisa_linux_dxc.zip
fi

python3 - "${TP_DIR}/LuisaRender" <<'PY'
import sys
from pathlib import Path

root = Path(sys.argv[1])

films_cmake = root / "src/films/CMakeLists.txt"
ftxt = films_cmake.read_text()
if "if (LUISA_COMPUTE_ENABLE_GUI)" not in ftxt:
    ftxt = ftxt.replace(
        "luisa_render_add_plugin(display CATEGORY film SOURCES display.cpp)",
        "if (LUISA_COMPUTE_ENABLE_GUI)\n    luisa_render_add_plugin(display CATEGORY film SOURCES display.cpp)\nendif ()",
    )
    films_cmake.write_text(ftxt)

media_cmake = root / "src/media/CMakeLists.txt"
mtxt = media_cmake.read_text()
if "heterogeneous" not in mtxt:
    mtxt += "\nluisa_render_add_plugin(heterogeneous CATEGORY medium SOURCES heterogeneous.cpp)\n"
    media_cmake.write_text(mtxt)

film_h = root / "src/base/film.h"
fhtxt = film_h.read_text()
if "set_in_memory_target" not in fhtxt:
    fhtxt = fhtxt.replace(
        "        const Film *_film;",
        "        const Film *_film;\n        float4 *_in_memory_target{nullptr};",
    ).replace(
        "        virtual ~Instance() noexcept = default;",
        "        virtual ~Instance() noexcept = default;\n        void set_in_memory_target(float4 *target) noexcept { _in_memory_target = target; }\n        [[nodiscard]] float4 *in_memory_target() const noexcept { return _in_memory_target; }",
    )
    film_h.write_text(fhtxt)

integ_cpp = root / "src/base/integrator.cpp"
itxt = integ_cpp.read_text()
if "in_memory_target()" not in itxt:
    itxt = itxt.replace(
        "            auto film_path = camera->node()->file();\n            save_image(film_path, reinterpret_cast<const float *>(pixels.data()), resolution);",
        "            if (auto *dst = camera->film()->in_memory_target(); dst != nullptr) {\n"
        "                std::memcpy(dst, pixels.data(), pixel_count * sizeof(float4));\n"
        "            } else {\n"
        "                auto film_path = camera->node()->file();\n"
        "                save_image(film_path, reinterpret_cast<const float *>(pixels.data()), resolution);\n"
        "            }",
    )
    integ_cpp.write_text(itxt)

color_cpp = root / "src/films/color.cpp"
ctxt = color_cpp.read_text()
if "mutable Buffer<float4> _image;" in ctxt:
    ctxt = ctxt.replace("mutable Buffer<float4> _image;", "mutable Buffer<float> _image;")
    ctxt = ctxt.replace("std::shared_future<Shader1D<Buffer<float4>>> _clear_image;", "std::shared_future<Shader1D<Buffer<float>>> _clear_image;")
    ctxt = ctxt.replace("std::shared_future<Shader1D<Buffer<float4>, Buffer<float4>>> _convert_image;", "std::shared_future<Shader1D<Buffer<float>, Buffer<float4>>> _convert_image;")
    ctxt = ctxt.replace("Kernel1D clear_image_kernel = [](BufferFloat4 image) noexcept {\n        image.write(dispatch_x(), make_float4(0.f));", "Kernel1D clear_image_kernel = [](BufferFloat image) noexcept {\n        image.write(dispatch_x(), 0.f);")
    ctxt = ctxt.replace("Kernel1D convert_image_kernel = [this](BufferFloat4 accum, BufferFloat4 output) noexcept {\n        auto i = dispatch_x();\n        auto c = accum.read(i);", "Kernel1D convert_image_kernel = [this](BufferFloat accum, BufferFloat4 output) noexcept {\n        auto i = dispatch_x();\n        auto base = i * 4u;\n        auto c = make_float4(accum.read(base + 0u), accum.read(base + 1u), accum.read(base + 2u), accum.read(base + 3u));")
    ctxt = ctxt.replace("auto pixel_id = pixel.y * node()->resolution().x + pixel.x;", "auto pixel_id = pixel.y * node()->resolution().x + pixel.x;\n    auto base = pixel_id * 4u;")
    ctxt = ctxt.replace("_image->atomic(pixel_id).x.fetch_add(c.x);\n            _image->atomic(pixel_id).y.fetch_add(c.y);\n            _image->atomic(pixel_id).z.fetch_add(c.z);", "_image->atomic(base + 0u).fetch_add(c.x);\n            _image->atomic(base + 1u).fetch_add(c.y);\n            _image->atomic(base + 2u).fetch_add(c.z);")
    ctxt = ctxt.replace("_image->atomic(pixel_id).w.fetch_add(effective_spp);", "_image->atomic(base + 3u).fetch_add(effective_spp);")
    ctxt = ctxt.replace("_image->write(pixel_id, make_float4(inf, 0.f, 0.f, 1.f));", "_image->write(base + 0u, inf);\n            _image->write(base + 1u, 0.f);\n            _image->write(base + 2u, 0.f);\n            _image->write(base + 3u, 1.f);")
    ctxt = ctxt.replace("if (!_image) { _image = pipeline().device().create_buffer<float4>(pixel_count); }", "if (!_image) { _image = pipeline().device().create_buffer<float>(pixel_count * 4u); }")
    ctxt = ctxt.replace("command_buffer << _clear_image.get()(_image).dispatch(pixel_count);", "command_buffer << _clear_image.get()(_image).dispatch(pixel_count * 4u);")
    ctxt = ctxt.replace("auto i = pixel.y * width + pixel.x;\n    auto c = _image->read(i);", "auto i = pixel.y * width + pixel.x;\n    auto base = i * 4u;\n    auto c = make_float4(_image->read(base + 0u), _image->read(base + 1u), _image->read(base + 2u), _image->read(base + 3u));")
    color_cpp.write_text(ctxt)

imageio_h = root / "src/util/imageio.h"
ihtxt = imageio_h.read_text()
if "register_cached_memory_image" not in ihtxt:
    ihtxt = ihtxt.replace(
        "}// namespace luisa::render",
        "void register_cached_memory_image(luisa::string_view key, uint2 resolution,\n"
        "                                  const void *pixels, bool is_float32) noexcept;\n"
        "[[nodiscard]] bool has_cached_memory_image(luisa::string_view key) noexcept;\n\n"
        "}// namespace luisa::render",
    )
    imageio_h.write_text(ihtxt)

imageio_cpp = root / "src/util/imageio.cpp"
ictxt = imageio_cpp.read_text()
if "register_cached_memory_image" not in ictxt:
    ictxt = ictxt.replace(
        "    auto path_string = path.string();\n",
        "    auto path_string = path.string();\n"
        "    if (path_string.starts_with(\"mem://\")) {\n"
        "        extern LoadedImage lookup_cached_memory_image_impl(luisa::string_view key) noexcept;\n"
        "        if (auto cached = lookup_cached_memory_image_impl(path_string)) {\n"
        "            return cached;\n"
        "        }\n"
        "    }\n",
    )
    ictxt = ictxt.replace(
        "}// namespace luisa::render",
        "namespace {\n"
        "struct CachedMemImageEntry {\n"
        "    uint2 resolution{};\n"
        "    bool isFloat32{false};\n"
        "    luisa::vector<uint8_t> bytes;\n"
        "};\n"
        "auto &memory_image_cache_mutex() noexcept {\n"
        "    static std::mutex m;\n"
        "    return m;\n"
        "}\n"
        "auto &memory_image_cache_map() noexcept {\n"
        "    static luisa::unordered_map<luisa::string, CachedMemImageEntry> map;\n"
        "    return map;\n"
        "}\n"
        "}// namespace\n\n"
        "void register_cached_memory_image(luisa::string_view key, uint2 resolution,\n"
        "                                  const void *pixels, bool is_float32) noexcept {\n"
        "    if (pixels == nullptr || resolution.x == 0u || resolution.y == 0u) {\n"
        "        return;\n"
        "    }\n"
        "    const size_t pixelCount = static_cast<size_t>(resolution.x) * resolution.y;\n"
        "    const size_t byteCount = pixelCount * (is_float32 ? sizeof(float) * 4u : 4u);\n"
        "    CachedMemImageEntry entry;\n"
        "    entry.resolution = resolution;\n"
        "    entry.isFloat32 = is_float32;\n"
        "    entry.bytes.resize(byteCount);\n"
        "    std::memcpy(entry.bytes.data(), pixels, byteCount);\n"
        "    std::scoped_lock lock{memory_image_cache_mutex()};\n"
        "    memory_image_cache_map().insert_or_assign(luisa::string{key}, std::move(entry));\n"
        "}\n\n"
        "bool has_cached_memory_image(luisa::string_view key) noexcept {\n"
        "    std::scoped_lock lock{memory_image_cache_mutex()};\n"
        "    return memory_image_cache_map().find(key) != memory_image_cache_map().end();\n"
        "}\n\n"
        "LoadedImage lookup_cached_memory_image_impl(luisa::string_view key) noexcept {\n"
        "    std::scoped_lock lock{memory_image_cache_mutex()};\n"
        "    auto &map = memory_image_cache_map();\n"
        "    auto it = map.find(key);\n"
        "    if (it == map.end() || it->second.bytes.empty()) {\n"
        "        return {};\n"
        "    }\n"
        "    const auto &entry = it->second;\n"
        "    const auto storage = entry.isFloat32 ? compute::PixelStorage::FLOAT4 : compute::PixelStorage::BYTE4;\n"
        "    auto out = LoadedImage::create(entry.resolution, storage);\n"
        "    std::memcpy(out.pixels(), entry.bytes.data(), entry.bytes.size());\n"
        "    return out;\n"
        "}\n\n"
        "}// namespace luisa::render",
    )
    imageio_cpp.write_text(ictxt)

apps_cmake = root / "src/apps/CMakeLists.txt"
atxt = apps_cmake.read_text()
if "stucanvas_luisa_bridge" not in atxt:
    atxt += """
set(_sc_luisa_bridge_src "${CMAKE_SOURCE_DIR}/../../src/luisa_bridge.cpp")
if (EXISTS "${_sc_luisa_bridge_src}")
    add_library(stucanvas_luisa_bridge SHARED "${_sc_luisa_bridge_src}")
    target_include_directories(stucanvas_luisa_bridge PRIVATE "${CMAKE_SOURCE_DIR}/../../src")
    target_link_libraries(stucanvas_luisa_bridge PRIVATE luisa::render)
    install(TARGETS stucanvas_luisa_bridge
            LIBRARY DESTINATION ${CMAKE_INSTALL_BINDIR}
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif ()
"""
    apps_cmake.write_text(atxt)
PY

if [[ ! -f "${TP_DIR}/LuisaRender/build/bin/libstucanvas_luisa_bridge.so" ]]; then
    cmake -S "${TP_DIR}/LuisaRender" -B "${TP_DIR}/LuisaRender/build" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_C_COMPILER=clang \
        -DCMAKE_CXX_COMPILER=clang++ \
        -DCMAKE_DISABLE_FIND_PACKAGE_PkgConfig=ON \
        -DLUISA_RENDER_BUILD_TESTS=OFF \
        -DLUISA_COMPUTE_ENABLE_VULKAN=ON \
        -DLUISA_COMPUTE_VK_SDK_DIR="${TP_DIR}/luisa_vk_sdk" \
        -DLUISA_COMPUTE_ENABLE_CUDA=OFF \
        -DLUISA_COMPUTE_ENABLE_DX=OFF \
        -DLUISA_COMPUTE_ENABLE_METAL=OFF \
        -DLUISA_COMPUTE_ENABLE_CPU=OFF \
        -DLUISA_COMPUTE_ENABLE_FALLBACK=OFF \
        -DLUISA_COMPUTE_ENABLE_REMOTE=OFF \
        -DLUISA_COMPUTE_ENABLE_GUI=OFF
    cmake --build "${TP_DIR}/LuisaRender/build" --target stucanvas_luisa_bridge -j"$(nproc)"
    cp -f "${TP_DIR}/luisa_vk_sdk/libdxcompiler.so" "${TP_DIR}/LuisaRender/build/bin/libdxcompiler.so"
fi

echo "=== 8. Fetching & building NVIDIA Flow 2 (sparse-voxel fluid/gas/smoke/fire) ==="
if [[ ! -d "${TP_DIR}/nvflow/.git" ]]; then
    mkdir -p "${TP_DIR}/nvflow"
    git -C "${TP_DIR}/nvflow" init -q
    git -C "${TP_DIR}/nvflow" remote add origin "https://github.com/NVIDIA-Omniverse/PhysX.git"
    git -C "${TP_DIR}/nvflow" fetch --depth 1 --filter=blob:none origin f87feb8
    git -C "${TP_DIR}/nvflow" sparse-checkout init --cone
    git -C "${TP_DIR}/nvflow" sparse-checkout set flow
    git -C "${TP_DIR}/nvflow" checkout -q FETCH_HEAD
fi
if [[ ! -f "${TP_DIR}/nvflow/flow/_build/linux-x86_64/release/libnvflowext.so" ]]; then
    (
        cd "${TP_DIR}/nvflow/flow"
        source ./buildtools/packman/packman pull ./dependencies.xml -p "linux-$(uname -m)"
        ./generate_projects.sh
        make -C _compiler/gmake2 config=release_x86_64 nvflow nvflowext -j"$(nproc)"
    )
fi

echo "=== Done! You can now build StuCanvas-Reborn: ==="
echo "  cmake --preset clang-release && cmake --build --preset clang-release && ctest --preset clang-release"
