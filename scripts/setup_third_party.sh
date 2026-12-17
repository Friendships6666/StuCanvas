#!/usr/bin/env bash
set -euo pipefail

# Prepare the pinned source dependencies and populate the locked Cargo cache.
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TP_DIR="${ROOT_DIR}/third_party"

usage() {
    cat <<'EOF'
Usage: scripts/setup_third_party.sh [--skip-cycles] [--skip-nvflow-runtime]

Downloads dependencies and builds Skia. By default it also prepares the
Cycles worker and NVIDIA Flow runtime. Flow headers are always fetched.
Set STUCANVAS_JOBS to limit build parallelism.
See BUILDING.md and DEPENDENCIES.md for system prerequisites.
EOF
}

build_cycles=1
build_nvflow=1
while (($#)); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --skip-cycles) build_cycles=0 ;;
        --skip-nvflow-runtime) build_nvflow=0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done

fail() { printf 'setup_third_party: %s\n' "$*" >&2; exit 1; }
[[ $(uname -s) == Linux && $(uname -m) == x86_64 ]] || fail 'Linux x86_64 is required'
for cmd in git curl tar cargo rustc python3 clang clang++ clang-scan-deps cmake ninja mold pkg-config; do
    command -v "$cmd" >/dev/null || fail "missing $cmd (see DEPENDENCIES.md)"
done
jobs="${STUCANVAS_JOBS:-$(nproc)}"
[[ $jobs =~ ^[1-9][0-9]*$ ]] || fail 'STUCANVAS_JOBS must be a positive integer'
mkdir -p "$TP_DIR"

clone_pinned() {
    local name="$1" url="$2" rev="$3" sparse_path="${4:-}"
    local dir="${TP_DIR}/${name}" current
    if [[ -e ${dir}/.git ]] && current=$(git -C "$dir" rev-parse --verify HEAD 2>/dev/null); then
        [[ $current == "$rev" ]] || fail "$dir is at $current; expected $rev. Preserve local changes before switching revisions."
        echo "[reuse] $name @ $rev"
        return
    fi
    mkdir -p "$dir"
    git -C "$dir" init -q
    if ! git -C "$dir" remote get-url origin >/dev/null 2>&1; then
        git -C "$dir" remote add origin "$url"
    fi
    [[ $(git -C "$dir" remote get-url origin) == "$url" ]] || fail "$dir has an unexpected origin"
    echo "[fetch] $name @ $rev"
    if [[ -n $sparse_path ]]; then
        git -C "$dir" sparse-checkout set "$sparse_path"
    fi
    git -C "$dir" fetch --depth 1 origin "$rev"
    git -C "$dir" checkout --detach -q FETCH_HEAD
}

echo "=== 1. Fetching pinned third-party repositories ==="
clone_pinned vulkan-headers https://github.com/KhronosGroup/Vulkan-Headers.git d277a0a3cda9c682708c93279f0c72cd6b0ae3f3
clone_pinned vma https://github.com/GPUOpen-LibrariesAndSDKs/VulkanMemoryAllocator.git 0f1a757da579831283413295cc7f3b47eb521c77
clone_pinned stb https://github.com/nothings/stb.git 6b5799bae8a1fe3792691ef4b72ae26434c3e799
clone_pinned jolt https://github.com/jrouwe/JoltPhysics.git 7c06cfc25903844e2b9e1618bb7b107969f9b607
clone_pinned box2d https://github.com/erincatto/box2d.git a394b5b698e40bdd3e14f005018deb44d7630f6c
clone_pinned ipc-toolkit https://github.com/ipc-sim/ipc-toolkit.git a0a5bbf8fe3dff1016c8f1d36561e7b2720674ec
clone_pinned StuPlot https://github.com/Friendships6666/StuPlot.git 43720a246dbaf0f61e67171db806f758852b01d9
clone_pinned skia https://skia.googlesource.com/skia.git 044893652d327bbd814e942a0d765ccc5031f827
clone_pinned imgui https://github.com/ocornut/imgui.git c84ec1e19e0c04d45c79e8f9885f8f8bb39fefc6
clone_pinned nvflow https://github.com/NVIDIA-Omniverse/PhysX.git f87feb8a733d81fe168e427656bdcc11be104187 flow
if ((build_cycles)); then
    clone_pinned optix-dev https://github.com/NVIDIA/optix-dev.git f1f6dd803f3159992d248178f6e09421c6eb8b6d
    clone_pinned cycles https://github.com/blender/cycles.git 6ea3d9bcd81a24e880f3b0cb71863cc8077c3288
fi

echo "=== 2. Fetching Slang compiler (v2026.23) ==="
if [[ ! -x "${TP_DIR}/slang/bin/slangc" ]]; then
    mkdir -p "${TP_DIR}/slang"
    curl -fsSL "https://github.com/shader-slang/slang/releases/download/v2026.23/slang-2026.23-linux-x86_64.tar.gz" \
        | tar -xz -C "${TP_DIR}/slang"
fi

slang_version=$("${TP_DIR}/slang/bin/slangc" -version 2>&1) || fail "Slang compiler failed: $slang_version"
[[ $slang_version == 2026.23 ]] || fail "expected Slang 2026.23 under third_party/slang; got $slang_version"

echo "=== 3. Fetching locked Rust crates for offline FFI build ==="
cargo fetch --locked --target x86_64-unknown-linux-gnu \
    --manifest-path "${ROOT_DIR}/rust/ffi_backend/Cargo.toml"

echo "=== 4. Building Skia (Ganesh + Vulkan + SkParagraph/SVG) ==="
skia_targets=(skia skparagraph skshaper svg skresources skcms wuffs skunicode_core skunicode_icu)
missing_skia=0
for lib in "${skia_targets[@]}"; do
    [[ -s "${TP_DIR}/skia/out/Release/lib${lib}.a" ]] || missing_skia=1
done
if ((missing_skia)); then
    (
        cd "${TP_DIR}/skia"
        python3 tools/git-sync-deps
        [[ -x bin/gn ]] || python3 bin/fetch-gn
        bin/gn gen out/Release --args='is_official_build=true is_debug=false skia_use_vulkan=true skia_use_gl=false skia_use_system_expat=true skia_use_system_icu=true skia_use_system_libjpeg_turbo=true skia_use_system_libpng=true skia_use_system_libwebp=true skia_use_system_zlib=true skia_use_system_harfbuzz=true skia_use_system_freetype2=true skia_enable_svg=true skia_enable_skparagraph=true skia_enable_skshaper=true cc="clang" cxx="clang++"'
        ninja -C out/Release -j "$jobs" "${skia_targets[@]}"
    )
fi

if ((build_cycles)); then
echo "=== 5. Patching & building Cycles worker + CUDA/OptiX kernels ==="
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
   [[ "${ROOT_DIR}/src/cycles_shader_graph.h" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]] || \
   [[ "${ROOT_DIR}/src/designated_init_only.h" -nt "${TP_DIR}/cycles/build/bin/stucanvas_cycles_worker" ]]; then
    if [[ ! -s "${TP_DIR}/cycles/lib/linux_x64/deps.md" ]]; then
        command -v git-lfs >/dev/null || fail 'git-lfs is required to download the Cycles libraries'
        (cd "${TP_DIR}/cycles" && python3 src/cmake/make_update.py --no-cycles)
    fi
    cuda_archs="${STUCANVAS_CUDA_ARCHS:-compute_75;sm_75;sm_86;sm_89;sm_120}"
    cuda_args=()
    if [[ -n ${STUCANVAS_CUDA_HOST_COMPILER:-} ]]; then
        cuda_args+=("-DCUDA_HOST_COMPILER=${STUCANVAS_CUDA_HOST_COMPILER}")
    fi
    cmake -S "${TP_DIR}/cycles" -B "${TP_DIR}/cycles/build" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DWITH_CYCLES_STANDALONE=ON \
        -DWITH_CYCLES_STANDALONE_GUI=OFF \
        -DWITH_CYCLES_DEVICE_CUDA=ON \
        -DWITH_CYCLES_CUDA_BINARIES=ON \
        -DCYCLES_CUDA_BINARIES_ARCH="$cuda_archs" \
        "${cuda_args[@]}" \n        -DWITH_CYCLES_DEVICE_HIP=OFF \
        -DWITH_CYCLES_DEVICE_HIPRT=OFF \
        -DWITH_CYCLES_DEVICE_ONEAPI=OFF \
        -DWITH_CYCLES_DEVICE_OPTIX=ON \
        -DOPTIX_ROOT_DIR="${TP_DIR}/optix-dev" \
        -DWITH_CYCLES_OSL=OFF \
        -DWITH_CYCLES_OPENVDB=ON \
        -DWITH_CYCLES_OPENIMAGEDENOISE=ON \
        -DWITH_CYCLES_EMBREE=ON
    cmake --build "${TP_DIR}/cycles/build" \
        --target stucanvas_cycles_worker cycles_kernel_cuda cycles_kernel_optix \
        -j "$jobs"
    mkdir -p "${TP_DIR}/cycles/build/bin/lib"
    find "${TP_DIR}/cycles/build/src/kernel/device" -name "*.zst" -exec ln -sf {} "${TP_DIR}/cycles/build/bin/lib/" \;
    ln -sf ../../openjph/lib/libopenjph.so.0.25 "${TP_DIR}/cycles/lib/linux_x64/openimageio/lib/libopenjph.so.0.25" 2>/dev/null || true
fi

fi

echo "=== 6. NVIDIA Flow runtime ==="
if ((build_nvflow)) && [[ ! -s "${TP_DIR}/nvflow/flow/_build/linux-x86_64/release/libnvflowext.so" ||
                          ! -s "${TP_DIR}/nvflow/flow/_build/linux-x86_64/release/libnvflow.so" ]]; then
    command -v make >/dev/null || fail 'make is required to build the Flow runtime'
    (
        cd "${TP_DIR}/nvflow/flow"
        # Packman changes shell flags when sourced; confine that to its own process.
        bash ./buildtools/packman/packman pull ./dependencies.xml -p linux-x86_64
        ./generate_projects.sh
        make -C _compiler/gmake2 config=release_x86_64 nvflow nvflowext -j "$jobs"
    )
fi

echo "=== Done! You can now build StuCanvas-Reborn: ==="
echo "  cmake --preset clang-release && cmake --build --preset clang-release && ctest --preset clang-release"
