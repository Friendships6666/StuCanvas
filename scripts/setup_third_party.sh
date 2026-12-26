#!/usr/bin/env bash
set -euo pipefail

# Prepare pinned open-source third-party dependencies and locked Cargo cache.
# NOTE: Proprietary NVIDIA SDKs (OptiX, NGX/DLSS, CUDA) are intentionally NOT
# redistributed or bundled in this repository. Users supply local SDK paths via
# CMake cache variables (VORTEX_OPTIX_INCLUDE_DIR, VORTEX_NGX_SDK_DIR) if desired.

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TP_DIR="${ROOT_DIR}/third_party"

usage() {
    cat <<'EOF'
Usage: scripts/setup_third_party.sh [--skip-skia] [--skip-nvflow-headers]

Fetches pinned open-source third-party repositories, initializes the
third_party/vortex submodule, downloads Slang v2026.23, fetches locked Rust
crates, and builds Skia.

No proprietary NVIDIA SDKs (OptiX, NGX/DLSS, CUDA) are downloaded or distributed
by this script. Pass -DVORTEX_OPTIX_INCLUDE_DIR=... and optionally
-DVORTEX_NGX_SDK_DIR=... at CMake configure time when building with local SDKs.

Environment variables:
  STUCANVAS_JOBS   Build parallelism (defaults to nproc)
  SKIA_CC          C compiler for Skia build (default: clang)
  SKIA_CXX         C++ compiler for Skia build (default: clang++)
EOF
}

build_skia=1
fetch_nvflow_headers=1
while (($#)); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --skip-skia) build_skia=0 ;;
        --skip-nvflow-headers) fetch_nvflow_headers=0 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done

fail() { printf 'setup_third_party: %s\n' "$*" >&2; exit 1; }
[[ $(uname -s) == Linux && $(uname -m) == x86_64 ]] || fail 'Linux x86_64 is required'
for cmd in git curl tar cargo rustc python3 cmake ninja mold pkg-config; do
    command -v "$cmd" >/dev/null || fail "missing $cmd (see DEPENDENCIES.md)"
done
if ! command -v clang++ >/dev/null && ! command -v g++ >/dev/null; then
    fail 'missing C++23 compiler (install clang++ or g++)'
fi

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

echo "=== 1. Initializing Vortex submodule ==="
git -C "$ROOT_DIR" submodule update --init --recursive third_party/vortex

echo "=== 2. Fetching pinned open-source third-party repositories ==="
clone_pinned vulkan-headers https://github.com/KhronosGroup/Vulkan-Headers.git d277a0a3cda9c682708c93279f0c72cd6b0ae3f3
clone_pinned vma https://github.com/GPUOpen-LibrariesAndSDKs/VulkanMemoryAllocator.git 0f1a757da579831283413295cc7f3b47eb521c77
clone_pinned stb https://github.com/nothings/stb.git 6b5799bae8a1fe3792691ef4b72ae26434c3e799
clone_pinned jolt https://github.com/jrouwe/JoltPhysics.git 7c06cfc25903844e2b9e1618bb7b107969f9b607
clone_pinned box2d https://github.com/erincatto/box2d.git a394b5b698e40bdd3e14f005018deb44d7630f6c
clone_pinned ipc-toolkit https://github.com/ipc-sim/ipc-toolkit.git a0a5bbf8fe3dff1016c8f1d36561e7b2720674ec
clone_pinned StuPlot https://github.com/Friendships6666/StuPlot.git 43720a246dbaf0f61e67171db806f758852b01d9
clone_pinned skia https://skia.googlesource.com/skia.git 044893652d327bbd814e942a0d765ccc5031f827
clone_pinned imgui https://github.com/ocornut/imgui.git c84ec1e19e0c04d45c79e8f9885f8f8bb39fefc6
if ((fetch_nvflow_headers)); then
    # Apache-2.0 PhysX Flow headers (no proprietary binary runtime bundled)
    clone_pinned nvflow https://github.com/NVIDIA-Omniverse/PhysX.git f87feb8a733d81fe168e427656bdcc11be104187 flow
fi

echo "=== 3. Fetching Slang compiler (v2026.23) ==="
if [[ ! -x "${TP_DIR}/slang/bin/slangc" ]]; then
    mkdir -p "${TP_DIR}/slang"
    curl -fsSL "https://github.com/shader-slang/slang/releases/download/v2026.23/slang-2026.23-linux-x86_64.tar.gz" \
        | tar -xz -C "${TP_DIR}/slang"
fi
slang_version=$("${TP_DIR}/slang/bin/slangc" -version 2>&1) || fail "Slang compiler failed: $slang_version"
[[ $slang_version == 2026.23 ]] || fail "expected Slang 2026.23 under third_party/slang; got $slang_version"

echo "=== 4. Fetching locked Rust crates for offline FFI build ==="
cargo fetch --locked --target x86_64-unknown-linux-gnu \
    --manifest-path "${ROOT_DIR}/rust/ffi_backend/Cargo.toml"

if ((build_skia)); then
    echo "=== 5. Building Skia (Ganesh + Vulkan + SkParagraph/SVG) ==="
    skia_targets=(skia skparagraph skshaper svg skresources skcms wuffs skunicode_core skunicode_icu)
    missing_skia=0
    for lib in "${skia_targets[@]}"; do
        [[ -s "${TP_DIR}/skia/out/Release/lib${lib}.a" ]] || missing_skia=1
    done
    if ((missing_skia)); then
        skia_cc="${SKIA_CC:-clang}"
        skia_cxx="${SKIA_CXX:-clang++}"
        command -v "$skia_cxx" >/dev/null || fail "missing $skia_cxx for Skia build"
        (
            cd "${TP_DIR}/skia"
            python3 tools/git-sync-deps
            [[ -x bin/gn ]] || python3 bin/fetch-gn
            bin/gn gen out/Release --args="is_official_build=true is_debug=false skia_use_vulkan=true skia_use_gl=false skia_use_system_expat=true skia_use_system_icu=true skia_use_system_libjpeg_turbo=true skia_use_system_libpng=true skia_use_system_libwebp=true skia_use_system_zlib=true skia_use_system_harfbuzz=true skia_use_system_freetype2=true skia_enable_svg=true skia_enable_skparagraph=true skia_enable_skshaper=true cc=\"${skia_cc}\" cxx=\"${skia_cxx}\""
            ninja -C out/Release -j "$jobs" "${skia_targets[@]}"
        )
    fi
fi

echo "=== Done! Build with Clang or GCC: ==="
echo "  Clang: cmake --preset clang-dev && cmake --build --preset clang-dev && ctest --preset clang-dev"
echo "  GCC:   cmake --preset gcc-dev   && cmake --build --preset gcc-dev   && ctest --preset gcc-dev"
