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
cycles_gpu_patch="${ROOT_DIR}/scripts/patches/cycles-gpu-output.patch"
if ! git -C "${TP_DIR}/cycles" apply --reverse --check "${cycles_gpu_patch}"; then
    git -C "${TP_DIR}/cycles" apply "${cycles_gpu_patch}"
fi

cycles_set_normal_patch="${ROOT_DIR}/scripts/patches/cycles-set-normal-literal.patch"
if ! git -C "${TP_DIR}/cycles" apply --reverse --check "${cycles_set_normal_patch}"; then
    git -C "${TP_DIR}/cycles" apply "${cycles_set_normal_patch}"
fi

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

if [[ ! -x "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${ROOT_DIR}/src/cycles_worker_main.cpp" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${cycles_gpu_patch}" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${cycles_set_normal_patch}" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${ROOT_DIR}/src/cycles_ipc_protocol.h" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${ROOT_DIR}/src/cycles_graph_data.h" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${ROOT_DIR}/src/cycles_graph_wire.h" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${ROOT_DIR}/src/cycles_shader_graph.h" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]]; then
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
        -DWITH_CYCLES_OSL=OFF \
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
