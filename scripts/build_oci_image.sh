#!/usr/bin/env bash
set -euo pipefail
shopt -s nullglob

# Reproducible Linux x86-64 NVIDIA OCI container SDK builder for StuCanvas-Reborn.
# Exclusively targets GCC 16+ (C++26 -freflection) + CUDA/OptiX on Linux x86-64,
# while strictly excluding any proprietary NVIDIA SDK files (OptiX headers, NGX/DLSS, CUDA libs).

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
compiler_choice=gcc
build=""
tag=""
stage_only=false
arch_base="${ARCH_BASE:-docker.io/library/archlinux:latest}"

usage() {
    cat <<'EOF'
Usage: scripts/build_oci_image.sh [OPTIONS] [IMAGE_TAG]

Options:
  --compiler gcc         Toolchain used for the build dir (GCC 16+ C++26 exclusive; default: gcc)
  --build-dir DIR        CMake build directory (default: build-gcc-dev)
  --arch-base IMAGE      Base Arch image or @sha256 digest for reproducibility
  --stage-only           Stage opt_stucanvas without building the OCI image
  -h, --help             Show this help
EOF
}

while (($#)); do
    case "$1" in
        --compiler) compiler_choice=${2:?missing compiler}; shift ;;
        --build-dir) build=${2:?missing build directory}; shift ;;
        --arch-base) arch_base=${2:?missing base image}; shift ;;
        --stage-only) stage_only=true ;;
        -h|--help) usage; exit 0 ;;
        -*) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
        *) tag=$1 ;;
    esac
    shift
done

fail() { printf 'SDK: %s\n' "$*" >&2; exit 1; }
[[ $(uname -sm) == 'Linux x86_64' ]] || fail 'Linux x86_64 is required'
case "$compiler_choice" in
    gcc) default_build="$root/build-gcc-dev"; expected_id=GNU; sdk_cxx=g++ ;;
    *) fail "unsupported --compiler '$compiler_choice' (StuCanvas C++26 -freflection requires GCC 16+)" ;;
esac
build="${build:-$default_build}"
tag="${tag:-stucanvas-sdk:gcc}"

for tool in cmake ninja mold ldd readelf git nm; do
    command -v "$tool" >/dev/null || fail "missing $tool"
done

oci_builder=""
if ! $stage_only; then
    if command -v buildah >/dev/null; then
        oci_builder=buildah
    elif command -v docker >/dev/null; then
        oci_builder=docker
    else
        fail 'missing OCI builder (install buildah or docker, or pass --stage-only)'
    fi
fi

build=$(realpath -e "$build")
cache="$build/CMakeCache.txt"
[[ -f $cache ]] || fail "configure $build first (e.g. cmake --preset gcc-dev -DVORTEX_OPTIX_INCLUDE_DIR=...)"
cache_value() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
[[ $(cache_value CMAKE_HOME_DIRECTORY) == "$root" ]] || fail 'build directory belongs to another source tree'
[[ $(cache_value STUCANVAS_BUILD_RUST_FFI) == ON ]] || fail 'SDK requires STUCANVAS_BUILD_RUST_FFI=ON'
[[ $(cache_value STUCANVAS_ENABLE_LTO) == OFF ]] || fail 'SDK requires STUCANVAS_ENABLE_LTO=OFF'
[[ $(cache_value VORTEX_ENABLE_OPTIX) == ON ]] || fail 'SDK requires VORTEX_ENABLE_OPTIX=ON (Linux + NVIDIA OptiX exclusive)'
use_prebuilt_phys=$(cache_value STUCANVAS_USE_PREBUILT_PHYSICS)
[[ -n $use_prebuilt_phys ]] || use_prebuilt_phys=OFF

compiler=$(cache_value CMAKE_CXX_COMPILER)
compiler_ver_out=$("$compiler" --version)
[[ $compiler_ver_out == *'g++'* || $compiler_ver_out == *'GCC'* ]] || fail "expected GCC 16+ build in $build, got: $compiler_ver_out"

third="$root/third_party"
physics=(Jolt box2d ipc_toolkit predicates tight_inclusion scalable_ccd spdlog TinyAD geogram_multi_precision)
skia=(skparagraph skshaper skunicode_icu skunicode_core svg skresources skia skcms wuffs)
resolve_phys_lib() {
    local lib="$1"
    if [[ $use_prebuilt_phys == ON && -s "$third/prebuilt_physics/lib/lib${lib}.a" ]]; then
        printf '%s\n' "$third/prebuilt_physics/lib/lib${lib}.a"
        return 0
    fi
    local found
    found=$(find "$build" -maxdepth 6 -type f -name "lib${lib}.a" -print -quit 2>/dev/null || true)
    if [[ -n $found && -s $found ]]; then
        printf '%s\n' "$found"
        return 0
    fi
    return 1
}
for lib in "${skia[@]}"; do [[ -s $third/skia/out/Release/lib$lib.a ]] || fail "missing Skia lib$lib.a"; done

cmake --build "$build" --target stucanvas -j "$(nproc)"
for lib in "${physics[@]}"; do resolve_phys_lib "$lib" >/dev/null || fail "missing physics archive lib${lib}.a"; done

stage=$(mktemp -d "$root/build-oci-stage.XXXXXX")
trap 'rm -rf -- "$stage"' EXIT
opt="$stage/opt_stucanvas"
mkdir -p "$opt/include/stucanvas/utils" "$opt/include/imgui" "$opt/lib/cmake/stucanvas" "$opt/bin" "$opt/share/stucanvas"

cp "$root"/src/*.cppm "$root"/src/designated_init_only.h "$opt/include/stucanvas/"
cp "$root"/src/utils/*.hpp "$opt/include/stucanvas/utils/"
cp -a "$third/StuPlot/include/stuplot" "$opt/include/"
cp "$third"/imgui/*.h "$third"/imgui/backends/imgui_impl_{sdl3,vulkan}.h "$opt/include/imgui/"
cp -a "$third/vulkan-headers/include/vulkan" "$third/vulkan-headers/include/vk_video" "$opt/include/"
cp "$root/docker/stucanvasConfig.cmake" "$opt/lib/cmake/stucanvas/"
cp "$root/docker/Containerfile" "$stage/"
cp -a "$root/docker/smoke" "$opt/share/stucanvas/sdk-smoke"
if [[ -f "$root/LICENSE" ]]; then
    mkdir -p "$opt/share/licenses/stucanvas"
    cp "$root/LICENSE" "$opt/share/licenses/stucanvas/LICENSE"
fi
if [[ -f "$root/api/api.json" ]]; then
    mkdir -p "$opt/share/stucanvas/api"
    cp "$root/api/api.json" "$opt/share/stucanvas/api/"
    cp "$root/ai_api.py" "$opt/share/stucanvas/"
fi

compiler_version=$(sed -n 's/^set(CMAKE_CXX_COMPILER_VERSION "\([0-9.]*\)")$/\1/p' "$build"/CMakeFiles/*/CMakeCXXCompiler.cmake | sort -u)
[[ $compiler_version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || fail 'cannot identify configured compiler version'
gcc_major="${compiler_version%%.*}"
(( gcc_major >= 16 )) || fail "GCC 16+ required for C++26 -freflection; found $compiler_version"
{
    printf 'set(STUCANVAS_SDK_COMPILER_ID "%s")\n' "$expected_id"
    printf 'set(STUCANVAS_SDK_COMPILER_VERSION "%s")\n' "$compiler_version"
} > "$opt/lib/cmake/stucanvas/stucanvasBuildInfo.cmake"

cp "$build/libstucanvas.a" "$opt/lib/"
cp "$build/libstucanvas_imgui.a" "$opt/lib/"
cp "$build/libstucanvas_modeling_kernels.a" "$opt/lib/"
cp "$build/libstucanvas_physics_solvers.a" "$opt/lib/"
cp "$build/third_party/vortex/libvortex_core.a" "$opt/lib/"
cp "$build/third_party/vortex/libvortex_optix.a" "$opt/lib/"
cp "$build/rust-target/release/libstucanvas_backend_ffi.a" "$opt/lib/"
for lib in "${physics[@]}"; do
    src_lib=$(resolve_phys_lib "$lib")
    cp "$src_lib" "$opt/lib/"
done
for lib in "${skia[@]}"; do cp "$third/skia/out/Release/lib$lib.a" "$opt/lib/"; done
if [[ -d "$build/physics_plugins" ]]; then
    plugins=("$build"/physics_plugins/*.so)
    if ((${#plugins[@]})); then
        mkdir -p "$opt/lib/physics_plugins"
        cp -a "${plugins[@]}" "$opt/lib/physics_plugins/"
    fi
fi

cp "$third/slang/bin/slangc" "$opt/bin/"
slang_libs=("$third"/slang/lib/*.so*)
((${#slang_libs[@]})) || fail 'Slang shared libraries not found'
cp -a "${slang_libs[@]}" "$opt/lib/"
slang_modules=("$third"/slang/lib/slang-standard-module-*)
if ((${#slang_modules[@]})); then cp -a "${slang_modules[@]}" "$opt/lib/"; fi

# Strict non-redistribution check: forbid any proprietary NVIDIA SDK files or NGX symbols.
if find "$opt" \( -iname '*nvngx*' -o -iname 'optix*.h' -o -iname '*libcuda*' -o -iname '*libcudart*' \) | grep -q .; then
    fail 'proprietary NVIDIA SDK artifact detected in staging tree; aborting'
fi
if nm -u "$opt/lib/libvortex_optix.a" 2>/dev/null | grep -Eq 'NVSDK_NGX'; then
    fail 'libvortex_optix.a links proprietary NVIDIA NGX/DLSS symbols; rebuild SDK with -DVORTEX_NGX_SDK_DIR=/nonexistent'
fi

source_epoch=$(git -C "$root" log -1 --format=%ct 2>/dev/null || date +%s)
{
    printf 'Source commit: '; git -C "$root" rev-parse HEAD
    printf 'Source dirty: '; if [[ -n $(git -C "$root" status --porcelain) ]]; then echo yes; else echo no; fi
    printf 'SOURCE_DATE_EPOCH: %s\n' "$source_epoch"
    printf '\n[Platform]\n'; uname -smr
    ldd --version | sed -n '1p'
    printf '\n[Toolchain]\n'; "$compiler" --version; cmake --version; ninja --version; mold --version
    if command -v nvcc >/dev/null; then nvcc --version; fi
    if command -v rustc >/dev/null; then rustc --version; fi
    if command -v cargo >/dev/null; then cargo --version; fi
    printf '\n[CMake build settings]\n'
    sed -n -E '/^(STUCANVAS_[^:]+:BOOL|VORTEX_[^:]+:(BOOL|STRING)|CMAKE_BUILD_TYPE:STRING|CMAKE_LINKER_TYPE:STRING|CMAKE_GENERATOR:INTERNAL)=/p' "$cache" | LC_ALL=C sort
    printf '\n[Cargo lock digest]\n'; (cd "$root" && sha256sum rust/ffi_backend/Cargo.lock)
    if command -v pacman >/dev/null; then printf '\n[Host package versions]\n'; pacman -Q | LC_ALL=C sort; fi
} > "$opt/share/stucanvas/build-environment.txt"

output="$root/build-oci-stage-${compiler_choice}"
rm -rf -- "$output"
mv -- "$stage" "$output"
trap - EXIT
printf 'SDK staged: %s/opt_stucanvas\n' "$output"

if ! $stage_only; then
    if [[ $oci_builder == buildah ]]; then
        buildah bud --layers \
            --build-arg "ARCH_BASE=${arch_base}" \
            --build-arg "SDK_COMPILER=${sdk_cxx}" \
            --build-arg "SOURCE_DATE_EPOCH=${source_epoch}" \
            -f "$output/Containerfile" -t "$tag" "$output"
    else
        docker build \
            --build-arg "ARCH_BASE=${arch_base}" \
            --build-arg "SDK_COMPILER=${sdk_cxx}" \
            --build-arg "SOURCE_DATE_EPOCH=${source_epoch}" \
            -f "$output/Containerfile" -t "$tag" "$output"
    fi
fi
