# Building StuCanvas-Reborn

StuCanvas-Reborn targets Linux x86-64 and supports both **Clang (C++23 modules)** and **GCC (C++23 modules)** out of the box.

## 1. Prerequisites & Open-Source Third-Party Bootstrap

Install the system packages listed in [DEPENDENCIES.md](DEPENDENCIES.md), then run:

```sh
./scripts/setup_third_party.sh
```

> **NVIDIA SDK Policy**: No proprietary NVIDIA SDKs (OptiX, NGX/DLSS, CUDA) are distributed with this repository. Supply local paths via `-DVORTEX_OPTIX_INCLUDE_DIR=...` and optionally `-DVORTEX_NGX_SDK_DIR=...` when building with local NVIDIA hardware.

## 2. Build & Test (Clang and GCC)

### Clang (Incremental Dev / Full LTO Release)

```sh
cmake --preset clang-dev
cmake --build --preset clang-dev
ctest --preset clang-dev
```

For full-LTO release builds, replace `clang-dev` with `clang-release`.

### GCC (Incremental Dev / Full LTO Release)

```sh
cmake --preset gcc-dev
cmake --build --preset gcc-dev
ctest --preset gcc-dev
```

For full-LTO release builds, replace `gcc-dev` with `gcc-release`.

All `buildPresets` use `"jobs": 0` (full CPU core parallelism). Pass `-DSTUCANVAS_USE_PREBUILT_PHYSICS=OFF` on a fresh build directory to build Jolt, Box2D, and IPC Toolkit from source.

## 3. Offline Rust FFI Cache Check

```sh
cargo fetch --locked --offline --target x86_64-unknown-linux-gnu \
  --manifest-path rust/ffi_backend/Cargo.toml
```

## 4. Reproducible Linux Container SDK

Use [`scripts/build_oci_image.sh`](scripts/build_oci_image.sh) and [`docker/Containerfile`](docker/Containerfile) to build a reproducible Linux OCI image (strictly excluding proprietary NVIDIA SDKs) and smoke-test C++23 module consumption with both Clang and GCC:

```sh
./scripts/build_oci_image.sh --compiler clang --build-dir build-clang-dev stucanvas-sdk:clang
./scripts/build_oci_image.sh --compiler gcc   --build-dir build-gcc-dev   stucanvas-sdk:gcc
```

Pin `ARCH_BASE=docker.io/library/archlinux@sha256:...` when calling Buildah/Docker to freeze the base rootfs for byte-level reproducible container builds.
