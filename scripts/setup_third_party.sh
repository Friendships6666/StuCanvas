#!/usr/bin/env bash
set -euo pipefail

# Prepare pinned open-source third-party dependencies and locked Cargo cache.
# Platform policy: Linux x86-64 + NVIDIA GPU (CUDA + user-supplied OptiX) + GCC 16+ (C++26).
# NOTE: Proprietary NVIDIA SDKs (OptiX, NGX/DLSS, CUDA) are intentionally NOT
# downloaded, bundled, or redistributed by this repository. Users MUST download
# NVIDIA OptiX SDK (9.1+) themselves and provide OPTIX_INCLUDE_DIR / -DVORTEX_OPTIX_INCLUDE_DIR=...

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TP_DIR="${ROOT_DIR}/third_party"

usage() {
    cat <<'EOF'
Usage: scripts/setup_third_party.sh [--skip-skia] [--skip-nvflow-headers] [--skip-optix-check] [--setup-semantic-venv]

Fetches pinned open-source third-party repositories, initializes the
third_party/vortex submodule, downloads Slang v2026.23, fetches locked Rust
crates, and builds Skia.

Platform & NVIDIA SDK policy:
  - Exclusively targets Linux x86-64 with an NVIDIA GPU (CUDA + OptiX) and GCC 16+ (C++26 -freflection).
  - No proprietary NVIDIA SDKs (OptiX, NGX/DLSS, CUDA) are downloaded or distributed.
  - Download NVIDIA OptiX SDK (9.1+) yourself from https://developer.nvidia.com/designworks/optix/download
    and set OPTIX_INCLUDE_DIR=/path/to/optix/include (or pass -DVORTEX_OPTIX_INCLUDE_DIR=...).

Options:
  --skip-skia            Skip building Skia static libraries
  --skip-nvflow-headers  Skip fetching Apache-2.0 PhysX Flow headers
  --skip-optix-check     Skip checking for local nvcc and optix.h during bootstrap
  --setup-semantic-venv  Create .venv-semantic (Python 3.12 + PyTorch cu128 + sentence-transformers)
                         for GPU-accelerated semantic API search

Environment variables:
  OPTIX_INCLUDE_DIR  Path to user-downloaded NVIDIA OptiX include/ directory (containing optix.h)
  STUCANVAS_JOBS     Build parallelism (defaults to nproc)
  SKIA_CC            C compiler for Skia build (default: clang if available, else gcc)
  SKIA_CXX           C++ compiler for Skia build (default: clang++ if available, else g++)
  SEMANTIC_PYTHON    Python 3.12 interpreter for --setup-semantic-venv (default: python3.12)
EOF
}

build_skia=1
fetch_nvflow_headers=1
check_optix=1
setup_semantic_venv=0
while (($#)); do
    case "$1" in
        --help|-h) usage; exit 0 ;;
        --skip-skia) build_skia=0 ;;
        --skip-nvflow-headers) fetch_nvflow_headers=0 ;;
        --skip-optix-check) check_optix=0 ;;
        --setup-semantic-venv) setup_semantic_venv=1 ;;
        *) usage >&2; exit 2 ;;
    esac
    shift
done

fail() { printf 'setup_third_party: %s\n' "$*" >&2; exit 1; }
[[ $(uname -s) == Linux && $(uname -m) == x86_64 ]] || fail 'Linux x86_64 is required (Linux + NVIDIA exclusive)'
for cmd in git curl tar cargo rustc python3 cmake ninja mold pkg-config g++; do
    command -v "$cmd" >/dev/null || fail "missing $cmd (see DEPENDENCIES.md)"
done

gcc_major=$(g++ -dumpversion | cut -d. -f1)
if [[ ! $gcc_major =~ ^[0-9]+$ ]] || (( gcc_major < 16 )); then
    fail "GCC 16+ is required for C++26 modules and P2996 reflection (-freflection); found g++ $(g++ -dumpversion)"
fi

if ((check_optix)); then
    command -v nvcc >/dev/null || fail 'missing NVIDIA CUDA Toolkit (nvcc). Install CUDA 12.8+ (Linux + NVIDIA exclusive).'
    optix_dir=""
    for cand in \
        "${OPTIX_INCLUDE_DIR:-}" \
        "${TP_DIR}/optix-dev/include" \
        "${TP_DIR}/vortex/third_party/optix-dev/include" \
        "/opt/optix/include" \
        "/usr/include/optix" \
        "/usr/local/include/optix"; do
        if [[ -n $cand && -f "${cand}/optix.h" ]]; then
            optix_dir="$cand"
            break
        fi
    done
    if [[ -z $optix_dir ]]; then
        fail "NVIDIA OptiX SDK headers (optix.h) are REQUIRED and not redistributed. Download OptiX 9.1+ from https://developer.nvidia.com/designworks/optix/download and set OPTIX_INCLUDE_DIR=/path/to/optix/include (or pass --skip-optix-check)."
    fi
    echo "[ok] GCC $(g++ -dumpversion), nvcc $(nvcc --version | sed -n 's/.*release \([0-9.]*\).*/\1/p'), OptiX headers at ${optix_dir}"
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
        if [[ -z ${SKIA_CC:-} ]]; then
            if command -v clang >/dev/null; then skia_cc=clang; else skia_cc=gcc; fi
        else
            skia_cc="${SKIA_CC}"
        fi
        if [[ -z ${SKIA_CXX:-} ]]; then
            if command -v clang++ >/dev/null; then skia_cxx=clang++; else skia_cxx=g++; fi
        else
            skia_cxx="${SKIA_CXX}"
        fi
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

if ((setup_semantic_venv)); then
    echo "=== 6. Setting up GPU semantic search Python venv (.venv-semantic) ==="
    sem_py="${SEMANTIC_PYTHON:-python3.12}"
    command -v "$sem_py" >/dev/null || fail "missing $sem_py for GPU semantic search venv (PyTorch cu128 requires Python 3.12)"
    if [[ ! -x "${ROOT_DIR}/.venv-semantic/bin/python" ]]; then
        "$sem_py" -m venv "${ROOT_DIR}/.venv-semantic"
    fi
    "${ROOT_DIR}/.venv-semantic/bin/pip" install --upgrade pip
    "${ROOT_DIR}/.venv-semantic/bin/pip" install torch --index-url https://download.pytorch.org/whl/cu128
    "${ROOT_DIR}/.venv-semantic/bin/pip" install sentence-transformers
fi

echo "=== Done! Build with GCC 16+ (C++26 -freflection) + CUDA/OptiX: ==="
echo "  cmake --preset gcc-dev -DVORTEX_OPTIX_INCLUDE_DIR=/path/to/optix/include"
echo "  cmake --build --preset gcc-dev && ctest --preset gcc-dev"
