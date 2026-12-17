#!/usr/bin/env bash
set -euo pipefail
shopt -s nullglob

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
build="$root/build-clang-dev"
tag=stucanvas-sdk:latest
stage_only=false
with_cycles=false
while (($#)); do
    case "$1" in
        --build-dir) build=${2:?missing build directory}; shift ;;
        --stage-only) stage_only=true ;;
        --with-cycles) with_cycles=true ;;
        -h|--help) echo 'usage: build_oci_image.sh [--build-dir DIR] [--stage-only] [--with-cycles] [IMAGE_TAG]'; exit 0 ;;
        -*) printf 'Unknown option: %s\n' "$1" >&2; exit 2 ;;
        *) tag=$1 ;;
    esac
    shift
done
fail() { printf 'SDK: %s\n' "$*" >&2; exit 1; }
[[ $(uname -sm) == 'Linux x86_64' ]] || fail 'Linux x86_64 is required'
for tool in cmake ninja mold ldd readelf git; do command -v "$tool" >/dev/null || fail "missing $tool"; done
if ! $stage_only; then command -v buildah >/dev/null || fail 'missing Buildah'; fi
if $with_cycles; then command -v patchelf >/dev/null || fail '--with-cycles requires patchelf'; fi
build=$(realpath -e "$build")
cache="$build/CMakeCache.txt"
[[ -f $cache ]] || fail "configure $build first"
cache_value() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
[[ $(cache_value CMAKE_HOME_DIRECTORY) == "$root" ]] || fail 'build directory belongs to another source tree'
[[ $(cache_value STUCANVAS_BUILD_RUST_FFI) == ON ]] || fail 'SDK requires STUCANVAS_BUILD_RUST_FFI=ON'
[[ $(cache_value STUCANVAS_ENABLE_LTO) == OFF ]] || fail 'SDK requires STUCANVAS_ENABLE_LTO=OFF'
[[ $(cache_value STUCANVAS_USE_PREBUILT_PHYSICS) == ON ]] || fail 'SDK requires STUCANVAS_USE_PREBUILT_PHYSICS=ON'
compiler=$(cache_value CMAKE_CXX_COMPILER)
[[ $("$compiler" --version) == *'clang version'* ]] || fail 'SDK staging requires a Clang build'
third="$root/third_party"
physics=(Jolt box2d ipc_toolkit predicates tight_inclusion scalable_ccd spdlog TinyAD geogram_multi_precision)
skia=(skparagraph skshaper skunicode_icu skunicode_core svg skresources skia skcms wuffs)
for lib in "${physics[@]}"; do [[ -s $third/prebuilt_physics/lib/lib$lib.a ]] || fail "missing prebuilt physics lib$lib.a"; done
for lib in "${skia[@]}"; do [[ -s $third/skia/out/Release/lib$lib.a ]] || fail "missing Skia lib$lib.a"; done
cmake --build "$build" --target stucanvas_backend

# Keep previous successful staging if an input is missing.
stage=$(mktemp -d "$root/build-oci-stage.XXXXXX")
trap 'rm -rf -- "$stage"' EXIT
opt="$stage/opt_stucanvas"
mkdir -p "$opt/include/stucanvas/utils" "$opt/include/imgui" "$opt/lib/cmake/stucanvas" "$opt/bin" "$opt/share/stucanvas"
cp "$root"/src/*.cppm "$root"/src/{cycles_graph_data.h,designated_init_only.h} "$opt/include/stucanvas/"
cp "$root"/src/utils/*.hpp "$opt/include/stucanvas/utils/"
cp -a "$third/StuPlot/include/stuplot" "$opt/include/"
cp "$third"/imgui/*.h "$third"/imgui/backends/imgui_impl_{sdl3,vulkan}.h "$opt/include/imgui/"
cp -a "$third/vulkan-headers/include/vulkan" "$third/vulkan-headers/include/vk_video" "$opt/include/"
cp "$root/docker/stucanvasConfig.cmake" "$opt/lib/cmake/stucanvas/"
cp "$root/docker/Containerfile" "$stage/"
cp -a "$root/docker/smoke" "$opt/share/stucanvas/sdk-smoke"
clang_version=$(sed -n 's/^set(CMAKE_CXX_COMPILER_VERSION "\([0-9.]*\)")$/\1/p' "$build"/CMakeFiles/*/CMakeCXXCompiler.cmake | sort -u)
[[ $clang_version =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || fail 'cannot identify configured Clang version'
printf 'set(STUCANVAS_SDK_CLANG_VERSION "%s")\n' "$clang_version" > "$opt/lib/cmake/stucanvas/stucanvasBuildInfo.cmake"
cp "$build"/libstucanvas_{backend,imgui,geometry_backends,physics_backends}.a "$opt/lib/"
cp "$build/rust-target/release/libstucanvas_backend_ffi.a" "$opt/lib/"
for lib in "${physics[@]}"; do cp "$third/prebuilt_physics/lib/lib$lib.a" "$opt/lib/"; done
for lib in "${skia[@]}"; do cp "$third/skia/out/Release/lib$lib.a" "$opt/lib/"; done
cp "$third/slang/bin/slangc" "$opt/bin/"
slang_libs=("$third"/slang/lib/*.so*)
((${#slang_libs[@]})) || fail 'Slang shared libraries not found'
cp -a "${slang_libs[@]}" "$opt/lib/"
slang_modules=("$third"/slang/lib/slang-standard-module-*)
if ((${#slang_modules[@]})); then cp -a "${slang_modules[@]}" "$opt/lib/"; fi

if $with_cycles; then
    worker_src="$third/cycles/build/bin"
    worker_dst="$opt/libexec/stucanvas/cycles"
    mkdir -p "$worker_dst"/{lib,extlib,shader}
    cp "$worker_src/stucanvas_cycles_worker" "$worker_dst/stucanvas_cycles_worker"
    kernels=("$worker_src"/lib/*)
    if ((${#kernels[@]})); then cp -L "${kernels[@]}" "$worker_dst/lib/"; fi
    shaders=("$worker_src"/shader/*.oso)
    if ((${#shaders[@]})); then cp -L "${shaders[@]}" "$worker_dst/shader/"; fi
    worker_deps=$(ldd "$worker_src/stucanvas_cycles_worker")
    [[ $worker_deps != *'not found'* ]] || fail "unresolved Cycles libraries: $worker_deps"
    while read -r soname path; do
        [[ $path == "$third/cycles/lib/"* ]] || continue
        cp -L "$path" "$worker_dst/extlib/$soname"
        patchelf --force-rpath --set-rpath '$ORIGIN' "$worker_dst/extlib/$soname"
    done < <(awk '$2 == "=>" && $3 ~ /^\// { print $1, $3 }' <<<"$worker_deps")
    patchelf --force-rpath --set-rpath '$ORIGIN/extlib' "$worker_dst/stucanvas_cycles_worker"
fi

{
    printf 'Source commit: '; git -C "$root" rev-parse HEAD
    printf 'Source dirty: '; if [[ -n $(git -C "$root" status --porcelain) ]]; then echo yes; else echo no; fi
    printf '\n[Platform]\n'; uname -smr
    ldd --version | sed -n '1p'
    printf '\n[Toolchain]\n'; "$compiler" --version; cmake --version; ninja --version; mold --version
    if command -v rustc >/dev/null; then rustc --version; fi
    if command -v cargo >/dev/null; then cargo --version; fi
    printf '\n[CPU flags; prebuilt physics uses -march=native]\n'
    awk -F ': *' '$1 ~ /^flags/ {print $2; exit}' /proc/cpuinfo
    printf '\n[CMake build settings]\n'
    sed -n -E '/^(STUCANVAS_[^:]+:BOOL|CMAKE_BUILD_TYPE:STRING|CMAKE_LINKER_TYPE:STRING|CMAKE_GENERATOR:INTERNAL)=/p' "$cache"
    printf '\n[Cargo lock digest]\n'; (cd "$root" && sha256sum rust/ffi_backend/Cargo.lock)
    if command -v pacman >/dev/null; then printf '\n[Host package versions]\n'; pacman -Q; fi
    printf '\n[Optional Cycles worker]\n%s\n' "$with_cycles"
} > "$opt/share/stucanvas/build-environment.txt"

output="$root/build-oci-stage"
rm -rf -- "$output"
mv -- "$stage" "$output"
trap - EXIT
printf 'SDK staged: %s/opt_stucanvas\n' "$output"
if ! $stage_only; then
    buildah bud --layers -f "$output/Containerfile" -t "$tag" "$output"
fi
