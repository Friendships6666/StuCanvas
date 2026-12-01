#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAGE_DIR="${ROOT_DIR}/build-oci-stage"
OPT_DIR="${STAGE_DIR}/opt_stucanvas"
IMAGE_TAG="${1:-stucanvas-sdk:latest}"

echo "[1/4] Preparing clean OCI staging directory: ${STAGE_DIR}"
rm -rf "${STAGE_DIR}"
mkdir -p \
    "${OPT_DIR}/include/stucanvas" \
    "${OPT_DIR}/include/imgui" \
    "${OPT_DIR}/lib/cmake/stucanvas" \
    "${OPT_DIR}/libexec/stucanvas/cycles/lib" \
    "${OPT_DIR}/libexec/stucanvas/cycles/extlib" \
    "${OPT_DIR}/libexec/stucanvas/luisa" \
    "${OPT_DIR}/bin"

echo "[2/4] Copying C++23 module interfaces & CMake package config (zero NVIDIA SDK headers)..."
cp "${ROOT_DIR}"/src/*.cppm "${OPT_DIR}/include/stucanvas/"
cp "${ROOT_DIR}"/third_party/imgui/*.h "${OPT_DIR}/include/imgui/"
cp "${ROOT_DIR}/third_party/imgui/backends/imgui_impl_sdl3.h" "${OPT_DIR}/include/imgui/"
cp "${ROOT_DIR}/third_party/imgui/backends/imgui_impl_vulkan.h" "${OPT_DIR}/include/imgui/"
cp "${ROOT_DIR}/docker/stucanvasConfig.cmake" "${OPT_DIR}/lib/cmake/stucanvas/"

echo "[3/4] Copying precompiled StuCanvas backend, Filament, Skia, Physics & Rust FFI archives..."
cp "${ROOT_DIR}/build-clang-dev/libstucanvas_backend.a" "${OPT_DIR}/lib/"
cp "${ROOT_DIR}/build-clang-dev/libstucanvas_imgui.a" "${OPT_DIR}/lib/"
cp "${ROOT_DIR}/build-clang-dev/libstucanvas_geometry_backends.a" "${OPT_DIR}/lib/"
cp "${ROOT_DIR}/build-clang-dev/libstucanvas_physics_backends.a" "${OPT_DIR}/lib/"
cp "${ROOT_DIR}/build-clang-dev/_deps/jolt-build/libJolt.a" "${OPT_DIR}/lib/" 2>/dev/null || \
    find "${ROOT_DIR}/build-clang-dev" -name "libJolt.a" -exec cp {} "${OPT_DIR}/lib/" \;
find "${ROOT_DIR}/build-clang-dev" -name "libbox2d.a" -exec cp {} "${OPT_DIR}/lib/" \;
cp "${ROOT_DIR}/build-clang-dev/rust-target/release/libstucanvas_backend_ffi.a" "${OPT_DIR}/lib/"

for lib in libfilament.a libbackend.a libbluevk.a libfilamat.a libshaders.a \
           libfilabridge.a libfilaflat.a libibl-lite.a libgeometry.a \
           libutils.a libsmol-v.a libabseil.a libzstd.a; do
    cp "${ROOT_DIR}/third_party/filament/out/install/lib/x86_64/${lib}" "${OPT_DIR}/lib/"
done

for lib in libskparagraph.a libskshaper.a libskunicode_icu.a libskunicode_core.a \
           libsvg.a libskresources.a libskia.a libskcms.a libwuffs.a; do
    cp "${ROOT_DIR}/third_party/skia/out/Release/${lib}" "${OPT_DIR}/lib/"
done

echo "[4/4] Copying precompiled Cycles worker, multi-arch GPU kernels (sm_75..120 + OptiX), and runtime libs..."
cp "${ROOT_DIR}/third_party/cycles/build/bin/stucanvas_cycles_worker" "${OPT_DIR}/libexec/stucanvas/cycles/"
cp -L "${ROOT_DIR}"/third_party/cycles/build/bin/lib/* "${OPT_DIR}/libexec/stucanvas/cycles/lib/"

# Copy only the Cycles-bundled third-party shared libraries resolved via ldd (dereferencing symlinks)
ldd "${ROOT_DIR}/third_party/cycles/build/bin/stucanvas_cycles_worker" \
    | awk '/=>/ {print $3}' \
    | grep "^${ROOT_DIR}/third_party/cycles/lib/" \
    | sort -u \
    | while read -r so_path; do
        cp -L "${so_path}" "${OPT_DIR}/libexec/stucanvas/cycles/extlib/"
        # Also preserve SONAME symlink if filename differs
        so_dir="$(dirname "${so_path}")"
        so_base="$(basename "${so_path}")"
        so_soname="$(readelf -d "${so_path}" | sed -n 's/.*SONAME.*\[\(.*\)\].*/\1/p' | head -n1 || true)"
        if [[ -n "${so_soname}" && "${so_soname}" != "${so_base}" ]]; then
            ln -sf "${so_base}" "${OPT_DIR}/libexec/stucanvas/cycles/extlib/${so_soname}"
        fi
    done
cp -L "${ROOT_DIR}"/third_party/cycles/lib/linux_x64/openjph/lib/libopenjph.so* "${OPT_DIR}/libexec/stucanvas/cycles/extlib/" 2>/dev/null || true

echo "[4b/4] Copying precompiled LuisaRender Vulkan backend, plugins & C-ABI bridge..."
cp -L "${ROOT_DIR}"/third_party/LuisaRender/build/bin/*.so* "${OPT_DIR}/libexec/stucanvas/luisa/"

cp "${ROOT_DIR}/build-clang-dev/stucanvas_cycles_zerocopy_demo" "${STAGE_DIR}/cycles_demo"
cp "${ROOT_DIR}/docker/Containerfile" "${STAGE_DIR}/Containerfile"

echo "Staged size summary:"
du -sh "${OPT_DIR}" "${OPT_DIR}/lib" "${OPT_DIR}/libexec/stucanvas/cycles/lib" "${OPT_DIR}/libexec/stucanvas/cycles/extlib"

echo "Building OCI image '${IMAGE_TAG}' with Buildah..."
buildah bud --layers -f "${STAGE_DIR}/Containerfile" -t "${IMAGE_TAG}" "${STAGE_DIR}"
podman images "${IMAGE_TAG}"
